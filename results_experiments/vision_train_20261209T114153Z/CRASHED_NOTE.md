# Crashed run: no result (9 Dec 2026)

Started 11:41:53 UTC (batch 8, RTX 3050 6 GB laptop GPU). At about 11:44 UTC it failed with
`torch.AcceleratorError: CUDA error: unknown error` (results_live/queue_20261208/vision_train.log), and webots-bin.exe
crashed in the same second (Windows Application log, event 1000, 0xc0000409). Cause: a Windows Update. The System log
shows update activity from 11:45:03 (graphics settings, driver installation, user logoff at 11:45:07) and two restarts at
11:47:18 and 11:49:25 for the Windows 11 Insider Preview quality update 26320.10137 (KB5135634). Running Webots and the
training on the same GPU was NOT shown to cause the crash. No epoch finished, so there are no weights or metrics. The
training is repeated in phase 13. It runs while Webots is stopped, but only as a precaution.
