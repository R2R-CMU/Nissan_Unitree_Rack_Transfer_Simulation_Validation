"""Count scored, attempted transfers into D01–D05 in a station report snapshot."""
from collections import Counter
from datetime import datetime, timezone
import json
from pathlib import Path
import sys
from urllib.request import urlopen


def summarize(report):
    orders = []
    for run in report['runs']:
        for index, order in enumerate(run['by_order']):
            target = order.get('destination')
            if not order.get('attempted') or not isinstance(target,int) or not 1 <= target <= 5:
                continue
            orders.append(dict(run=run['slug'], order_index=index, cohort=run['cohort'],
                               sensor_profile=run['profile'], source=order['source'], destination=target,
                               seated=order['accepted'], intervention=order['operator_intervention'],
                               drop=order['drop'], stop=order['stop'], elapsed_s=order.get('cycle_seconds')))
    assert len({(row['run'],row['order_index']) for row in orders})==len(orders)
    totals = Counter(attempts=len(orders), seated=sum(o['seated'] for o in orders),
                     unaided=sum(o['seated'] and not o['intervention'] for o in orders),
                     drops=sum(o['drop'] for o in orders), interventions=sum(o['intervention'] for o in orders))
    return dict(as_of_utc=datetime.now(timezone.utc).isoformat(), scope='Scored full-source orders with simulated onboard sensors, attempted into D01–D05. Includes repeated development starts and multiple policies. Excludes assisted runs and restored phase experiments.', totals=totals, orders=orders)


if __name__ == '__main__':
    source, destination=sys.argv[1:]
    if source.startswith(('http://','https://')):
        with urlopen(source,timeout=30) as stream: report=json.load(stream)
    else:
        report=json.loads(Path(source).read_text())
    data=summarize(report)
    Path(destination).write_text(json.dumps(data,indent=2)+'\n')
    print(dict(data['totals']))
