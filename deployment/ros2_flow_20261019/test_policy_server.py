"""Local HTTP test policy service. It does not load OpenPI or a checkpoint."""
import argparse
import json
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from flow_contract import test_policy


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--run-dir", type=Path, required=True)
    parser.add_argument("--fail-after", type=int, default=10)
    args = parser.parse_args()
    stats = {"learned_policy": False, "successes": 0, "injected_failures": 0,
             "invalid_requests": 0}
    events = (args.run_dir / "service.events.jsonl").open("x", buffering=1)

    class Handler(BaseHTTPRequestHandler):
        def do_POST(self):
            try:
                if self.path != "/infer":
                    raise ValueError("Unknown route")
                length = int(self.headers.get("Content-Length", "0"))
                if not 0 < length <= 2_000_000:
                    raise ValueError("Invalid request size")
                obs = json.loads(self.rfile.read(length))
                if stats["successes"] >= args.fail_after:
                    stats["injected_failures"] += 1
                    self.respond(503, {"error": "intentional_policy_outage"})
                    events.write(json.dumps({"event": "injected_outage", "request_id": obs.get("request_id")}) + "\n")
                    return
                response = test_policy(obs)
                stats["successes"] += 1
                events.write(json.dumps({"event": "inference", "request_id": obs["request_id"],
                                         "image_mean": response["image_mean"], "state_dim": len(obs["state"])}) + "\n")
                self.respond(200, response)
            except (ValueError, KeyError, TypeError) as exc:
                stats["invalid_requests"] += 1
                self.respond(400, {"error": str(exc)})

        def respond(self, status, data):
            body = json.dumps(data).encode()
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *_args):
            pass

    server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    (args.run_dir / "service_address.json").write_text(json.dumps({
        "url": f"http://127.0.0.1:{server.server_port}/infer",
        "kind": "deterministic_test_service", "remote_autodl": False}), encoding="utf-8")
    try:
        server.serve_forever(poll_interval=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        events.close()
        (args.run_dir / "service.stats.json").write_text(json.dumps(stats, indent=2) + "\n")


if __name__ == "__main__":
    main()
