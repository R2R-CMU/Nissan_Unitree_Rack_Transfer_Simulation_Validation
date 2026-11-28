"""Find complete recordings and make each camera addressable at the same timecode."""
from pathlib import Path
import json
import re

from .camera_feed import VIEWS


def read_manifest(folder, prefix, label, base):
    file = folder / (prefix + '-views.json')
    if not file.is_file():
        return None
    meta = json.loads(file.read_text())
    available=[view for view in VIEWS if view in meta['views'] and (folder/f'{prefix}-{view}.mp4').is_file()]
    if not available:
        return None
    return dict(label=label, views={view: base + view for view in available},
                manifest=meta, full=True)


CURATED = {
    'accepted': ('s08-to-d08', 'B-pillar transfer · MuJoCo Warp'),
    '694d9e2d70c54ea28db92b523c57c1e5': ('capacity-station-s08', 'Operator test · B-pillar S08 → D08 · 36 s'),
    'hatch': ('s09-to-d09', 'Upper hatch · fitted nose cradle · MuJoCo Warp'),
    'door': ('s07-to-d07-thumb-cover', 'Back-door trim · prototype thumb cover · rack contact'),
    'mixed-warp': ('mixed-warp-web-guide', '2 of 3 placed · Warp · prototype midspan ledge'),
    'three-family': ('three-family-native', 'Three part types · native MuJoCo'),
}
RESULTS = Path(__file__).resolve().parent / 'results/compact-ui'
_recording_ids = '|'.join(re.escape(key) for key in ('reference', *CURATED))
POSTER_ROUTE = re.compile(r'/api/whole-body/poster/(' + '|'.join(re.escape(key) for key in CURATED) + r')')
_view_ids = '|'.join(re.escape(view) for view in VIEWS)
MOVIE_ROUTE = re.compile(rf'/api/whole-body/video/({_recording_ids}|[a-f0-9]{{32}}|onboard-[a-z0-9][a-z0-9_-]{{0,95}})/({_view_ids}|policy-head|policy-wrist)')


def library(directory, media):
    recordings = []
    default = read_manifest(media, 'rack-order', 'Factory rack trial', '/api/whole-body/video/reference/')
    if default:
        recordings.append(dict(id='reference', **default))
    for key, (folder, label) in CURATED.items():
        example = read_manifest(RESULTS / folder, 'film', label, f'/api/whole-body/video/{key}/')
        if example:
            if (RESULTS / folder / 'cover.jpg').is_file():
                example['poster'] = f'/api/whole-body/poster/{key}'
            recordings.append(dict(id=key, **example))
    included = {recording['id'] for recording in recordings}
    for folder in sorted(directory.iterdir(), key=lambda p: p.stat().st_mtime, reverse=True):
        if folder.name in included or not re.fullmatch(r'[a-f0-9]{32}', folder.name) or not folder.is_dir():
            continue
        summary = folder/'summary.json'
        if not summary.exists():
            continue
        report = json.loads(summary.read_text())
        label = f"{report.get('completed', 0)} of {report.get('orders_requested', 1)} placed · {report['t']:.0f} s"
        if report.get('status')=='canceled':
            label+=' · operator canceled'
        elif report.get('status')=='error':
            label+=' · simulator interrupted'
        item = read_manifest(folder, 'film', label, f'/api/whole-body/video/{folder.name}/') or read_manifest(folder/'recordings', 'film',label,f'/api/whole-body/video/{folder.name}/')
        if item and all(v in item['views'] for v in VIEWS):
            item['manifest']['placed_at_end_of_run']=report.get('completed',int(bool(report.get('success'))))
            recordings.append(dict(id=folder.name, **item))
    return recordings


def public_library(directory, media):
    from . import onboard_portal
    rows=library(directory,media)
    rows.extend(onboard_portal.library())
    keys=('encoded_seconds','frames','frame_rate','plan_size','placed_at_end_of_run','final_phase','playback_speed')
    for row in rows:
        row['manifest']={key:row['manifest'].get(key) for key in keys}
    return rows


def curated_poster(run):
    return RESULTS / CURATED[run][0] / 'cover.jpg'


def movie_path(media, state_directory, run, view):
    if run.startswith('onboard-'):
        from . import onboard_portal
        folder=onboard_portal.locate(run[len('onboard-'):])
        if view in ('policy-head','policy-wrist'):
            return onboard_portal.policy_film(folder,onboard_portal.read(folder/'onboard-score.json'),view.split('-')[1])
        _, directory=onboard_portal.film(folder)
        return directory / ('film-'+view+'.mp4') if directory and view in VIEWS else None
    if view not in VIEWS:
        return None
    if run=='reference':
        folder,prefix=media,'rack-order'
    elif run in CURATED and (RESULTS / CURATED[run][0] / ('film-' + view + '.mp4')).is_file():
        folder,prefix=RESULTS / CURATED[run][0],'film'
    elif re.fullmatch(r'[a-f0-9]{32}',run):
        folder,prefix=state_directory/run,'film'
    else:
        return None
    file=folder/f'{prefix}-{view}.mp4'
    return file if file.is_file() else folder/'recordings'/file.name



def terminal_picture(folder, view):
    """Decode the final recorded frame once for all viewers of a finished order."""
    import os
    import shutil
    import subprocess
    from tempfile import TemporaryDirectory

    if view not in VIEWS:return None
    for directory in (folder, folder / 'recordings'):
        movie=directory / f'film-{view}.mp4'
        if not movie.is_file():continue
        still=directory / f'last-{view}.jpg'
        if still.is_file() and still.stat().st_mtime_ns>=movie.stat().st_mtime_ns:return still
        ffmpeg=shutil.which('ffmpeg')
        if not ffmpeg:
            import imageio_ffmpeg
            ffmpeg=imageio_ffmpeg.get_ffmpeg_exe()
        with TemporaryDirectory(dir=directory) as tmp:
            output=Path(tmp)/'final.jpg'
            subprocess.run([ffmpeg,'-v','error','-threads','1','-sseof','-1','-i',str(movie),
                            '-vf','crop=iw:trunc(iw*9/16/2)*2:0:0','-threads','1','-update','1',
                            '-q:v','3',str(output)],check=True,timeout=16)
            if not output.exists():return None
            os.replace(output,still)
        return still
    return None
