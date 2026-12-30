"""UTF-8 JSON Lines worker. No filesystem paths or arbitrary functions in RPC."""
from contextlib import redirect_stdout
import json
import sys
from app.api import METHODS


def main():
    sys.stdin.reconfigure(encoding="utf-8")
    sys.stdout.reconfigure(encoding="utf-8")
    for line in sys.stdin:
        request_id = None
        try:
            request = json.loads(line)
            request_id = request.get("id")
            method = METHODS.get(request["method"])
            if method is None:
                raise ValueError("未知接口")
            with redirect_stdout(sys.stderr):
                result = method(**request.get("params", {}))
            response = json.dumps(dict(id=request_id, ok=True, result=result),
                                  ensure_ascii=False, allow_nan=False)
        except Exception as exc:
            response = json.dumps(dict(id=request_id, ok=False, error=str(exc)))
        print(response, flush=True)


if __name__ == "__main__":
    main()
