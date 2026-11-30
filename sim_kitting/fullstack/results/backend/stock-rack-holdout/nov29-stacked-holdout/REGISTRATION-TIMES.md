# Registration times — correction

The `registered` field in each `protocol.json` was typed by hand as an estimate and runs 1 to 16 minutes ahead of the
workstation clock; in several studies it is later than the first logged trial. The protocol files are hash-fixed and
are left unchanged. The actual order of events is given by the modification time of each `registered.sha256` (written
when the protocol was fixed) and the first `trial` line in `launches*.jsonl`. In every study the hash file precedes the
first trial.

| Study | Stated in protocol.json | registered.sha256 written (EST) | First trial logged (EST) |
|---|---|---|---|
| nov29-arm-slew | 21:00 | 20:58:29 | 20:59:23 |
| nov29-whole-body-reach | 21:25 | 21:24:15 | 21:30:33 |
| nov29-held-load-gaze | 22:05 | 21:57:07 | 22:00:57 |
| nov29-full-receiving-inserts | 22:25 | 22:08:57 | 22:19:07 |
| nov29-stacked-holdout | 22:55 | 22:49:41 | 22:51:45 |
| nov29-stacked-shipments | 23:00 | 22:50:19 | 22:53:48 |
| nov30-receiver-holdout | 01:50 | 01:43:28 | 01:45:29 |
| nov30-stand-source-holdout | 03:45 | 03:40:36 | 03:41:45 |
