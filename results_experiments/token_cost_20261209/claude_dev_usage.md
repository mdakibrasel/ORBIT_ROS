# Development-assistant token use (Claude Code session logs, 7 to 9 Dec 2026)

Source: the usage field of every assistant response in the local Claude Code transcripts for this project
(~/.claude/projects/c--Users-mdaki-Desktop-LLM-Robot-Project/*.jsonl, subagents included, each response counted once).
This is the coding assistant used to build the project, not a robot planner: the ORBIT runtime has no Claude client and
ANTHROPIC_API_KEY is empty, so no Claude planner results exist. Not part of the thesis (AI use is excluded from the
BME submission). No USD figure: these sessions ran under a subscription plan, so no per-token bill exists.

| Model | Responses | Input | Cache write | Cache read | Output |
|---|---:|---:|---:|---:|---:|
| claude-opus-5-5 | 2,955 | 6,594 | 5,370,296 | 644,596,849 | 1,970,563 |
| claude-haiku-5-5 | 15 | 32 | 119,712 | 237,143 | 21,295 |
| claude-fable-5.2 (via router) | 10 | 24 | 105,884 | 523,940 | 6,934 |
| claude-sonnet-5.5 (via router) | 7 | 14 | 58,794 | 325,855 | 1,894 |
| claude-fable-5 (via router) | 5 | 10 | 65,299 | 260,286 | 2,122 |

Responses per day: 7 Dec 415, 8 Dec 1,509, 9 Dec 1,167. Other (non-Claude, free) models in the same logs: 75 responses.
