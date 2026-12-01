"""Local deterministic transport test, NOT OpenPI or a learned checkpoint."""
import argparse
import json
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path
from contract import VIEWS, test_policy


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--run-dir', required=True, type=Path)
    args = parser.parse_args()
    stats = {'learned_policy': False, 'successes': 0, 'injected_failures': 0, 'invalid_requests': 0,
             'validated_view_counts': {v: 0 for v in VIEWS}, 'state_dimensions': [], 'action_dimensions': []}
    class Handler(BaseHTTPRequestHandler):
        def do_POST(self):
            try:
                length = int(self.headers.get('Content-Length', '0'))
                if self.path != '/infer' or not 0 < length <= 2_000_000:
                    raise ValueError('Invalid request route or length')
                obs = json.loads(self.rfile.read(length))
                if stats['successes'] >= 2:
                    stats['injected_failures'] += 1
                    self.respond(503, {'error': 'intentional_policy_outage'})
                    return
                result = test_policy(obs, stats['successes'])
                stats['successes'] += 1
                for v in VIEWS: stats['validated_view_counts'][v] += 1
                stats['state_dimensions'].append(len(obs['state']))
                stats['action_dimensions'].append(len(result['actions'][0]))
                self.respond(200, result)
            except (ValueError, KeyError, TypeError) as e:
                stats['invalid_requests'] += 1
                self.respond(400, {'error': str(e)})
        def respond(self, code, value):
            body = json.dumps(value).encode()
            self.send_response(code); self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(body))); self.end_headers(); self.wfile.write(body)
        def log_message(self, *_args): pass
    server = HTTPServer(('127.0.0.1', 0), Handler)
    (args.run_dir / 'service_address.json').write_text(json.dumps({'url': f'http://127.0.0.1:{server.server_port}/infer'}))
    try: server.serve_forever(poll_interval=0.1)
    except KeyboardInterrupt: pass
    finally:
        server.server_close()
        (args.run_dir / 'service.stats.json').write_text(json.dumps(stats, indent=2))


if __name__ == '__main__': main()
