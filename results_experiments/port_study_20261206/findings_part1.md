# Port study, 6 Dec 2026 (live, this machine)

1. `netsh int ipv4 show dynamicport tcp`: dynamic (ephemeral) TCP range **1024-15000** (start 1024, 13977 ports) on every
   TCP setting profile (Get-NetTCPSetting). Windows' own default is 49152-65535. Excluded ranges: 13508, 50000-50059.
2. Live sockets at the time: outgoing HTTPS connections had local ports 1026, 1587, 2074, 2346, 2347 (84 non-listening
   sockets in 1024-15000). Any program's outgoing connection can therefore be given 1235 or 1236 by Windows.
3. Webots R2027a asked for `--port=1235` while 1235 was in use listened on **1236**, silently (nothing on its console).
