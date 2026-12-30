"""UTF-8 JSON Lines worker. No filesystem paths or arbitrary functions in RPC."""
from contextlib import redirect_stdout
import json
import sys
from app.api import METHODS


def reject_constant(value):
    raise ValueError(f"JSON 不支持数值 {value}")


def main():
    sys.stdin.reconfigure(encoding="utf-8")
    sys.stdout.reconfigure(encoding="utf-8")
    for line in sys.stdin:
        request_id = None
        try:
            request = json.loads(line, parse_constant=reject_constant)
            if not isinstance(request, dict):
                raise ValueError("请求必须为 JSON 对象")
            if type(request.get("id")) not in (str, int, type(None)):
                raise ValueError("请求 id 应为整数或字符串")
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
