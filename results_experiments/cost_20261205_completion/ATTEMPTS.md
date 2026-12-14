# Cost experiment: completion attempts

The main run `results_experiments/cost_20261205/` (started 2026-12-05 09:22 UTC) planned 36 trials (6 tasks x 2 modes x 3
rounds). Nine of them never reached the robot because of Groq API quota errors: 8 x HTTP 429 (daily token limit,
round 2) and 1 x HTTP 413 (round 1, T4 stepwise, per-minute limit). Those records stay unchanged in that folder.

This folder holds the first attempt to complete those nine trials. Nothing in `trials.jsonl` is edited; failed attempts are
kept.

## Conditions

Same as the main run: provider Groq, model `openai/gpt-oss-120b`, same six task texts, same `tools/cost_experiment.py`
(new only: `--only REP/TASK/MODE`, which skips every other trial), same Webots world started fresh by the launcher, same
machine. Code changes between the runs affect error handling only:

- fix log #47 (`orbit_chat.py`): a Groq HTTP 400 `tool_use_failed` is sampled again instead of failing the trial;
- fix log #48 (`orbit_ros/metatool/executor.py`, `llm_io.py`): the planner's time budget excludes rate-limit sleeps.

Neither changes prompts, tool lists, routing or the token counts of a successful request. Rate-limit waiting is recorded
apart from model latency (`rate_limit_wait_s`), as in the main run.

## Attempt 1 (this folder, started 2026-12-05 18:52 UTC)

| Trial | Outcome | Usable observation | Note |
|---|---|---|---|
| 1 / T4_redbox / stepwise | success | yes | 8494 tokens, 1 retry, 5 s rate-limit wait (excluded from latency) |
| 2 / T2_kitchen / stepwise | HTTP 429 (daily tokens: 197,972 of 200,000 used) | no: quota failure | robot never reached |
| 2 / T2_kitchen / auto | HTTP 429 | no: quota failure | wall time 4117 s while waiting |
| 2 / T3_roundtrip / stepwise | HTTP 429 | no: quota failure | |
| 2 / T3_roundtrip / auto | HTTP 429 | no: quota failure | |
| 2 / T4_redbox / auto | HTTP 429 | no: quota failure | |
| 2 / T5_ambiguous / stepwise | success | yes | 1906 tokens, 272 s rate-limit wait (excluded from latency) |
| 2 / T5_ambiguous / auto | HTTP 429 | no: quota failure | |
| 2 / T6_bengali_kitchen / auto | HTTP 429 | no: quota failure | |

Attempted 9; usable observations 2 (both stepwise); quota failures 7. A quota failure is an API refusal before the robot
was reached, not a robot-task failure.

## Still pending

The seven trials above with HTTP 429. They are to be retried under the same conditions once the Groq daily quota allows,
into a separate folder (`cost_20261205_completion_retry1/`), so this attempt and the retry stay apart. The report's cost
table (Table 7.5) has not been changed with these results; it will be recomputed only from validated observations once
the retry is done.

## Retry 1, launch attempt (2026-12-05 about 21:35 UTC): did not start

`tools/cost_experiment.py --out results_experiments/cost_20261205_completion_retry1 --only` with the seven trials above.
The MCP server refused to start ("another orbit_nao MCP controller is already running for this project"): the author's
own ORBIT session (Webots on port 1235 and its MCP server, started 21:28 UTC) held the project's controller lock. No
trial ran, no API request was sent, and no `cost_20261205_completion_retry1/` folder was created. The author's session was
not stopped. The seven trials remain pending.

## Retry 1 (`results_experiments/cost_20261205_completion_retry1/`, 2026-12-05 about 22:40 UTC to 2026-12-06 about 00:45 UTC): finished

Launched after the author's session had ended (no listener on 1235, controller lock free, checked twice) and a one-request
Groq check returned HTTP 200. Same conditions and command as attempt 1 (`--only` the seven quota-failed trials); this
session's Webots on port 1236. The records of attempt 1 above are unchanged. Validation = robot state measured in Webots
before and after (start pose, final room, not fallen), provider token counts present, no quota error.

| Trial | Outcome | Validated | Measured |
|---|---|---|---|
| 2 / T2_kitchen / stepwise | success | yes | start (5.451, 3.450) living room -> (4.119, 5.612) kitchen, upright; 3 LLM calls, 6537 tokens, 0 s rate-limit wait, wall 108.9 s |
| 2 / T2_kitchen / auto | success | yes | start (5.449, 3.450) living room -> (4.125, 5.608) kitchen, upright; client 2 calls / 3667 tokens + planner 2 calls / 8896 tokens, 0 s rate-limit wait, wall 132.7 s |
| 2 / T3_roundtrip / stepwise | HTTP 429 (daily tokens: 198,357 of 200,000 used) | no: quota failure | 0 LLM calls accepted, 8 retries, 520 s waiting; robot not moved (start = end (5.449, 3.450), upright). Not a robot-task failure |
| 2 / T3_roundtrip / auto | HTTP 429 (daily tokens: 198,606 of 200,000 used) after the robot part had run | no: quota failure, not usable | planner 2 calls / 9110 tokens, plan done (go_to_room bedroom, go_to_room living_room); robot start (5.450, 3.450) living room -> end (5.327, 3.297) living room, upright. The client's next LLM call was refused (1 call / 1944 tokens accepted, 8 retries, 472 s waiting), so the trial has no final answer and is recorded as failed. Wall 4563.6 s, far above the 132.7 s of T2 auto, so it is not comparable either |
| 2 / T4_redbox / auto | HTTP 429 (daily tokens: 197,951 of 200,000 used) | no: quota failure | 0 LLM calls accepted (client 4 retries, 260 s waiting; planner not reached); robot not moved (start = end (5.449, 3.450) living room, upright). Wall 260.6 s. Not a robot-task failure |
| 2 / T5_ambiguous / auto | HTTP 429 (daily tokens: 198,511 of 200,000 used) | no: quota failure | routed as a question; client 1 call / 1985 tokens accepted, then refused (11 retries, 591 s waiting); robot not moved (start = end (5.449, 3.450) living room, upright). Wall 593.0 s. Not a robot-task failure |
| 2 / T6_bengali_kitchen / auto | HTTP 429 (daily tokens: 197,856 of 200,000 used) | no: quota failure | 0 LLM calls accepted (client 4 retries, 260 s waiting); robot not moved (start = end (5.450, 3.450) living room, upright). Wall 260.6 s. Not a robot-task failure |

Groq's daily limit is a rolling 24-hour window: the tokens used by attempt 1 (from 18:52 UTC) are not yet released.
Table 7.5 is not changed until all seven are done and validated.

Result of retry 1: 2 of 7 valid (T2_kitchen stepwise and auto); 5 refused by the provider's daily token limit (HTTP 429),
none of them a robot failure. In T3_roundtrip auto the robot part ran (bedroom and back) before the refusal, but the trial has
no final answer and its wall time is not comparable, so it is not usable either. The five need a second retry once the
rolling 24-hour window has released the tokens (or with a separately recorded provider/model); Table 7.5 stays unchanged.

## Retry 2 (`results_experiments/cost_20261205_completion_retry2/`, 2026-12-06 03:42 to 03:55 UTC): finished

The five trials still without a usable observation. Same provider, model, task texts, modes, `tools/cost_experiment.py --only`
and world as before, Webots on port 1236, home dock off. One change since retry 1: the Groq client now holds three API keys
(`GROQ_API_KEY`, `_2`, `_3`; fix log #63) and moves to the next key when one is refused, instead of waiting. The key that
answered is stored per trial (`client_key_id`, `client_keys`). Prompts, tool lists, routing and the model are unchanged, so the
token counts and the model latency of a request are not affected; only rate-limit waiting is, and that is excluded from
latency as before. During the run the first key reached its daily token limit (196,947 of 200,000) and the client changed to
the second and then the third key (logged `KEY CHANGE` lines); no request was refused in the end.

| Trial | Outcome | Validated | Measured |
|---|---|---|---|
| 2 / T3_roundtrip / stepwise | success | yes | start (5.451, 3.450) living room -> end (5.315, 3.205) living room, upright; `go_to_room` x2 (bedroom, living room); 4 LLM calls, 10,702 tokens, 0 s waiting; key groq#1; wall 263.6 s |
| 2 / T3_roundtrip / auto | success | yes | start (5.449, 3.450) -> end (5.274, 3.312) living room, upright; routed as instruction; client 2 calls / 3,732 tokens + planner 2 calls / 9,425 tokens; key groq#1; wall 264.9 s |
| 2 / T4_redbox / auto | success | yes | routed as question, `object_locations`; answer "The red box of table 1 is currently on table 1." (correct); robot not moved; client 4 calls / 13,717 tokens; key groq#2; wall 4.4 s |
| 2 / T5_ambiguous / auto | success | yes | routed as question; asked which box and which table; no tool call, robot not moved; 3 calls / 6,047 tokens; key groq#3; wall 2.6 s |
| 2 / T6_bengali_kitchen / auto | success | yes | start (5.450, 3.450) living room -> (4.136, 5.631) kitchen, upright; routed as instruction, `go_to_room(kitchen)`; client 2 / 3,669 + planner 2 / 8,886 tokens; key groq#3; wall 103.3 s |

No repeated or invalid tool calls. With this retry every one of the 36 planned (round, task, mode) trials has one usable
observation: 27 from the main run, 2 from attempt 1, 2 from retry 1 and 5 from retry 2. `tools/cost_table.py` builds the
report's table from the four folders (the first usable observation of each trial counts; quota refusals are not usable); it
reproduces the old Table 7.5 exactly from the main run alone. Table 7.5 is updated from this complete set.
