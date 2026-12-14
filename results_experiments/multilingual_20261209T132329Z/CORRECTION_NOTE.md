# Correction note (14 December 2026): token and cost fields

`summary.json` and `results.jsonl` are unchanged. Their language results (65 of 65 correct with Groq, Gemini
unavailable for all 65) are not affected. Their token and cost fields are too high and must not be quoted.

- Recorded in `summary.json`: Groq 781,464 input and 77,420 output tokens, USD 0.313.
- In the request database for this process (pid 4044, 13:23:29 to 14:46:05 UTC): 121 answered Groq requests, 508,385
  input and 55,146 output tokens, USD 0.207. See `../token_cost_20261209/token_cost.md`.
- All Groq and Gemini requests of 9 December together used 745,708 input tokens, so the first figure is impossible.
- Cause: the script counted every request between 0.5 s before and 0.5 s after each command, so a request at the edge
  was counted in two commands. The window also took in other processes and providers, so Gemini shows tokens although
  it answered nothing. Checked on 14 December: applying the old window to the request database gives exactly 781,464.
- Fix: `tools/multilingual_eval.py` now counts by request id and provider (test in `tests/test_multilingual_eval.py`).
