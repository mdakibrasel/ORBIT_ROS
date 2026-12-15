# LLM token use and cost (logs\llm_usage.db, prices configs\pricing.json)

paid-tier price applied to every ok call; refused calls cost nothing

## By model
- groq openai/gpt-oss-120b:  237 ok 450 refused  in  887,118 out  94,575  USD 0.3599
- gemini gemini-3.8-flash:    2 ok 400 refused  in    4,506 out     458  USD 0.0051
- gemini gemini-3.6-flash:    1 ok   0 refused  in      359 out     672  USD 0.0000  (+1 calls without price)

## By day (UTC)
- 2026-12-06:   39 ok  11 refused  in   76,856 out   6,417  USD 0.0299
- 2026-12-07:    9 ok   2 refused  in   36,402 out   2,912  USD 0.0141
- 2026-12-08:   11 ok   4 refused  in   33,017 out   2,460  USD 0.0126
- 2026-12-09:  181 ok 833 refused  in  745,708 out  83,916  USD 0.3084  (+1 calls without price)

**Total**:  240 ok 850 refused  in  891,983 out  95,705  USD 0.3650  (+1 calls without price)

## Per run
- plan_repair_20261208T032619Z (2026-12-08T03:26:19 to 03:26:32)
  - groq openai/gpt-oss-120b:    2 ok   1 refused  in    8,209 out     741  USD 0.0032  pids [15836]
- plan_repair_20261209T055321Z (2026-12-09T05:53:21 to 05:55:59)
  - groq openai/gpt-oss-120b:    3 ok   1 refused  in   12,753 out   2,240  USD 0.0058  pids [21940]
- plan_repair_20261209T095403Z (2026-12-09T09:54:03 to 09:57:08)
  - groq openai/gpt-oss-120b:    2 ok   0 refused  in    8,373 out   1,744  USD 0.0040  pids [8772]
- plan_repair_20261209T142216Z (2026-12-09T14:22:16 to 14:25:23)
  - groq openai/gpt-oss-120b:    3 ok   1 refused  in   12,835 out   2,951  USD 0.0063  pids [16388]
- multilingual_20261209T132329Z (2026-12-09T13:23:29 to 14:46:05)
  - groq openai/gpt-oss-120b:  121 ok 311 refused  in  508,385 out  55,146  USD 0.2069  pids [4044]
  - gemini gemini-3.8-flash:    0 ok 392 refused  in        0 out       0  USD 0.0000  pids [4044]
