"""Run the offline learning dashboard on localhost."""
import argparse
import gzip
from threading import BoundedSemaphore, Event, Lock, Timer
from uuid import UUID
import webbrowser

from flask import Flask, abort, jsonify, render_template, request, send_file

from simulation.catalog import LESSONS, P, PRESETS
from simulation.runner import run

app = Flask(__name__)
app.config["MAX_CONTENT_LENGTH"] = 256_000
jobs = {}
jobs_lock = Lock()
slots = BoundedSemaphore(2)


@app.get("/")
def index():
    return render_template("index.html")


@app.get("/guide")
def guide():
    return send_file("LEARNING_GUIDE.md", mimetype="text/plain; charset=utf-8")


@app.get("/api/catalog")
def catalog():
    return jsonify(parameters=P, presets=PRESETS, lessons=LESSONS)


@app.post("/api/run/<uuid:token>")
def execute(token: UUID):
    payload = request.get_json(silent=True)
    if not isinstance(payload, dict) or not isinstance(payload.get("environment"), dict):
        return jsonify(error="환경 설정을 확인하세요."), 400
    mode = payload.get("mode", "single")
    name = payload.get("algorithm")
    if (not isinstance(name, str) or mode not in ("single", "grid", "reference")
            or (mode == "grid" and name not in ("dijkstra", "astar"))):
        return jsonify(error="알고리즘 또는 비교 모드를 확인하세요."), 400
    if not slots.acquire(blocking=False):
        return jsonify(error="실행 중인 계산이 많습니다. 잠시 후 다시 실행하세요."), 429
    cancelled = Event()
    with jobs_lock:
        if token in jobs:
            slots.release()
            abort(409)
        jobs[token] = cancelled
    try:
        result = run(name, payload["environment"], payload.get("parameters", {}), mode, cancelled)
        if cancelled.is_set():
            return jsonify(error="실행이 취소되었습니다."), 409
        # Dataclass members are passed directly to avoid deep copying every trajectory.
        response = jsonify(traces=[vars(trace) for trace in result])
        if request.accept_encodings["gzip"] and response.content_length > 20_000:
            response.set_data(gzip.compress(response.get_data(), compresslevel=3))
            response.headers["Content-Encoding"] = "gzip"
            response.headers["Vary"] = "Accept-Encoding"
        return response
    except ValueError as error:
        return jsonify(error=str(error)), 400
    except Exception:
        app.logger.exception("Planning failed")
        return jsonify(error="계산 중 오류가 발생했습니다. 맵이나 설정을 변경해 다시 실행하세요."), 500
    finally:
        with jobs_lock:
            jobs.pop(token)
        slots.release()


@app.post("/api/cancel/<uuid:token>")
def cancel(token: UUID):
    with jobs_lock:
        if token in jobs:
            jobs[token].set()
    return "", 204


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8050)
    parser.add_argument("--no-browser", action="store_true")
    args = parser.parse_args()
    if not args.no_browser:
        timer = Timer(.8, webbrowser.open, [f"http://127.0.0.1:{args.port}"])
        timer.daemon = True
        timer.start()
    app.run(host="127.0.0.1", port=args.port, threaded=True)


if __name__ == "__main__":
    main()
