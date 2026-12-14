"""ChatModel retry after Groq's HTTP 400 `tool_use_failed` (fix log #47), against a local HTTP stub that answers like the
provider did live on 2026-12-05 (results_experiments/cost_20261205/trials.jsonl, rep 2, T6 stepwise). Code-level
verification only: the live error could not be triggered on demand."""
import json, threading, unittest
from http.server import BaseHTTPRequestHandler, HTTPServer

from orbit_chat import ChatModel, run_turn

TOOL_USE_FAILED = {"error": {"message": "Tool call validation failed: tool call validation failed: attempted to call tool "
                             "'go_to_room' which was not in request.tools", "type": "invalid_request_error",
                             "code": "tool_use_failed", "failed_generation": "{\"name\": \"go_to_room\"}"}}
CALL = {"role": "assistant", "content": "", "tool_calls": [{"id": "c1", "type": "function", "function": {
    "name": "go_to_room", "arguments": "{\"room\": \"kitchen\"}"}}]}
ANSWER = {"role": "assistant", "content": "I am in the kitchen."}


class Stub:
    """Serves a scripted list of (http_code, body) replies and records every request body."""
    def __init__(self, replies):
        self.replies, self.bodies = list(replies), []
        stub = self

        class H(BaseHTTPRequestHandler):
            def do_POST(self):
                stub.bodies.append(self.rfile.read(int(self.headers["Content-Length"])))
                code, body = stub.replies.pop(0) if stub.replies else (500, {"error": "no more replies"})
                data = json.dumps(body).encode()
                self.send_response(code); self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(data))); self.end_headers(); self.wfile.write(data)
            def log_message(self, *a): pass
        self.srv = HTTPServer(("127.0.0.1", 0), H)
        threading.Thread(target=self.srv.serve_forever, daemon=True).start()
        self.url = f"http://127.0.0.1:{self.srv.server_address[1]}"

    def close(self): self.srv.shutdown(); self.srv.server_close()


def ok(msg): return (200, {"choices": [{"message": msg}], "usage": {"prompt_tokens": 10, "completion_tokens": 2, "total_tokens": 12}})


class FakeMcp:
    def __init__(self): self.calls = []
    def call(self, name, args):
        self.calls.append((name, args)); return json.dumps({"status": "ok", "data": {"room": "kitchen"}})


TOOLS = [{"type": "function", "function": {"name": "go_to_room", "parameters": {"type": "object", "properties": {}}}}]


class TestToolUseFailedRetry(unittest.TestCase):
    def model(self, stub, retries=4):
        return ChatModel("groq", "openai/gpt-oss-120b", base_url=stub.url, api_key="test", timeout=10, max_retries=retries)

    def test_recovers_and_runs_the_tool_once(self):
        stub = Stub([(400, TOOL_USE_FAILED), ok(CALL), ok(ANSWER)])
        try:
            mcp, messages, log = FakeMcp(), [{"role": "system", "content": "s"}], []
            answer = run_turn(self.model(stub), mcp, messages, TOOLS, "go to the kitchen", out=log.append)
        finally:
            stub.close()
        self.assertEqual(answer, "I am in the kitchen.")
        self.assertEqual(mcp.calls, [("go_to_room", {"room": "kitchen"})])          # executed exactly once
        self.assertEqual(stub.bodies[0], stub.bodies[1])                           # the retry resent the identical request
        self.assertEqual([m["role"] for m in messages], ["system", "user", "assistant", "tool", "assistant"])
        self.assertEqual(sum(1 for m in messages if m.get("tool_calls")), 1)          # no duplicated assistant turn

    def test_exhausted_retries_raise_without_running_a_tool(self):
        stub = Stub([(400, TOOL_USE_FAILED)] * 3)
        try:
            mcp, messages = FakeMcp(), [{"role": "system", "content": "s"}]
            with self.assertRaises(RuntimeError) as cm:
                run_turn(self.model(stub, retries=2), mcp, messages, TOOLS, "go to the kitchen", out=lambda *_: None)
        finally:
            stub.close()
        self.assertIn("tool_use_failed", str(cm.exception))
        self.assertEqual(len(stub.bodies), 3)                                          # first try + 2 retries
        self.assertEqual(mcp.calls, [])
        self.assertEqual([m["role"] for m in messages], ["system", "user"])

    def test_other_400_errors_are_not_retried(self):
        stub = Stub([(400, {"error": {"message": "bad request", "code": "invalid_request"}})])
        try:
            with self.assertRaises(RuntimeError):
                self.model(stub).ask([{"role": "user", "content": "x"}], TOOLS)
        finally:
            stub.close()
        self.assertEqual(len(stub.bodies), 1)


if __name__ == "__main__":
    unittest.main()
