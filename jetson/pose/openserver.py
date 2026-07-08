from flask import Flask, request, jsonify
import subprocess
import os
import signal
import threading
import logging

app = Flask(__name__)

# 配置日志
logging.basicConfig(level=logging.DEBUG)
logger = logging.getLogger(__name__)

# 保存子进程对象
posetrack_process = None
dance_process = None
lock = threading.Lock()

def get_absolute_path(relative_path):
    """获取绝对路径"""
    return os.path.join(os.path.dirname(os.path.abspath(__file__)), relative_path)

@app.route("/control", methods=["POST"])
def control_posetrack():
    global posetrack_process

    data = request.get_json()
    if not data or 'open' not in data:
        return jsonify({"error": "Missing 'open' parameter"}), 400

    open_requested = data['open']

    with lock:
        if open_requested:
            if posetrack_process and posetrack_process.poll() is None:
                return jsonify({"status": "already running"}), 200

            try:
                venv_python = get_absolute_path("mp_env/bin/python")
                script_path = get_absolute_path("posetrack.py")

                command = [venv_python, script_path]
                logger.info(f"Starting posetrack with: {' '.join(command)}")

                posetrack_process = subprocess.Popen(
                    command,
                    cwd=os.path.dirname(script_path),
                    stdout=subprocess.PIPE,
                    stderr=subprocess.PIPE,
                    shell=False
                )

                return jsonify({"status": "started", "pid": posetrack_process.pid}), 200

            except Exception as e:
                logger.error(f"Failed to start posetrack: {str(e)}")
                return jsonify({"error": str(e)}), 500

        else:
            if posetrack_process and posetrack_process.poll() is None:
                try:
                    os.kill(posetrack_process.pid, signal.SIGTERM)
                    posetrack_process.wait(timeout=5)
                    return jsonify({"status": "stopped"}), 200
                except subprocess.TimeoutExpired:
                    os.kill(posetrack_process.pid, signal.SIGKILL)
                    return jsonify({"status": "force stopped"}), 200
                except Exception as e:
                    return jsonify({"error": f"Failed to stop: {e}"}), 500
            else:
                return jsonify({"status": "not running"}), 200

@app.route("/dance", methods=["POST"])
def control_dance():
    global dance_process

    data = request.get_json()
    if not data or 'open' not in data:
        return jsonify({"error": "Missing 'open' parameter"}), 400

    open_requested = data['open']

    with lock:
        if open_requested:
            if dance_process and dance_process.poll() is None:
                return jsonify({"status": "already running"}), 200

            try:
                venv_python = get_absolute_path("mp_env/bin/python")
                script_path = get_absolute_path("dance.py")

                command = [venv_python, script_path]
                logger.info(f"Starting dance with: {' '.join(command)}")

                dance_process = subprocess.Popen(
                    command,
                    cwd=os.path.dirname(script_path),
                    stdout=subprocess.PIPE,
                    stderr=subprocess.PIPE,
                    shell=False
                )

                return jsonify({"status": "started", "pid": dance_process.pid}), 200

            except Exception as e:
                logger.error(f"Failed to start dance: {str(e)}")
                return jsonify({"error": str(e)}), 500

        else:
            if dance_process and dance_process.poll() is None:
                try:
                    os.kill(dance_process.pid, signal.SIGTERM)
                    dance_process.wait(timeout=5)
                    return jsonify({"status": "stopped"}), 200
                except subprocess.TimeoutExpired:
                    os.kill(dance_process.pid, signal.SIGKILL)
                    return jsonify({"status": "force stopped"}), 200
                except Exception as e:
                    return jsonify({"error": f"Failed to stop: {e}"}), 500
            else:
                return jsonify({"status": "not running"}), 200

if __name__ == "__main__":
    app.run(host="0.0.0.0", port=10000, debug=True)