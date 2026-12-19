import queue
import threading

import rclpy
import requests
from arise_ergo_core.lib import advisor_lib, alert_lib, hri_lib
from rclpy.node import Node
from arise_ergo_msgs.msg import ErgoAdvice, ErgoAlert, ErgoData, RULAScore
from arise_ergo_core.body_tracker import BodyTracker


class ErgoAdvisorNode(Node):
    """Explains ergo_alert events in natural language using a local LLM (Ollama).

    Per tracked body: listens to /humans/bodies/<body_id>/{ergo_alert, rula_score,
    ergo_data} and publishes /humans/bodies/<body_id>/ergo_advice.

    Scores stay deterministic: the model only phrases an explanation and a
    recommendation from the RULA partial scores. If the model is slow, down or
    answers badly, a template text is published instead, so /ergo_advice never
    goes silent because of the LLM.
    """

    def __init__(self):
        super().__init__('ergo_advisor')

        self.declare_parameter('llm_url', 'http://127.0.0.1:11434')
        self.declare_parameter('model', 'qwen2.5:7b-instruct')
        self.declare_parameter('timeout_s', 20.0)
        self.declare_parameter('language', 'en')

        # body_id -> {"subs", "pub", "rula", "ergo"}; also read by the worker thread
        self.bodies = {}
        self.lock = threading.Lock()
        self.tracker = BodyTracker(self, self._add_body, self._remove_body)

        self.session = requests.Session()
        # Bounded queue: alerts are rare, but if the model is slow only the most
        # recent situations are worth explaining.
        self.queue = queue.Queue(maxsize=3)
        self.worker = threading.Thread(target=self._worker_loop, daemon=True)
        self.worker.start()

        self.get_logger().info(
            f"Advisor started — model {self.get_parameter('model').value} "
            f"at {self.get_parameter('llm_url').value}")

    def _add_body(self, body_id):
        body = {"rula": None, "ergo": None}
        body["pub"] = self.create_publisher(
            ErgoAdvice, hri_lib.body_topic(body_id, hri_lib.ERGO_ADVICE), 10)
        body["subs"] = [
            self.create_subscription(
                RULAScore, hri_lib.body_topic(body_id, hri_lib.RULA_SCORE),
                lambda msg: body.__setitem__("rula", msg), 10),
            self.create_subscription(
                ErgoData, hri_lib.body_topic(body_id, hri_lib.ERGO_DATA),
                lambda msg: body.__setitem__("ergo", msg), 10),
            self.create_subscription(
                ErgoAlert, hri_lib.body_topic(body_id, hri_lib.ERGO_ALERT),
                lambda msg: self._on_alert(body_id, body, msg), 10),
        ]
        with self.lock:
            self.bodies[body_id] = body

    def _remove_body(self, body_id):
        with self.lock:
            body = self.bodies.pop(body_id, None)
            if body is None:
                return
            for sub in body["subs"]:
                self.destroy_subscription(sub)
            self.destroy_publisher(body["pub"])

    def _on_alert(self, body_id, body, msg):
        if msg.level not in (alert_lib.LEVEL_WARNING, alert_lib.LEVEL_CRITICAL):
            return
        if body["rula"] is None or body["ergo"] is None:
            self.get_logger().warning(
                f"Alert for body {body_id} before any score/ergo data, skipping")
            return

        job = {
            "body_id": body_id,
            "header": msg.header,
            "level": msg.level,
            "rula_score": msg.rula_score,
            "contributors": advisor_lib.top_contributors(body["rula"], body["ergo"]),
            "language": self.get_parameter('language').value,
        }
        try:
            self.queue.put_nowait(job)
        except queue.Full:
            try:
                self.queue.get_nowait()
            except queue.Empty:
                pass
            self.queue.put_nowait(job)

    def _ask_llm(self, job):
        messages = advisor_lib.build_messages(
            job["level"], job["rula_score"], job["contributors"], job["language"])
        payload = advisor_lib.build_request(self.get_parameter('model').value, messages)
        try:
            r = self.session.post(
                f"{self.get_parameter('llm_url').value}/api/chat",
                json=payload,
                timeout=self.get_parameter('timeout_s').value,
            )
            if r.status_code >= 300:
                self.get_logger().warning(f"LLM ← {r.status_code}: {r.text[:200]}")
                return None
            advice = advisor_lib.parse_response(r.json())
            if advice is None:
                self.get_logger().warning("LLM answer not usable, using template text")
            return advice
        except (requests.RequestException, ValueError) as e:
            self.get_logger().warning(f"LLM unreachable, using template text: {e}")
            return None

    def _worker_loop(self):
        while True:
            job = self.queue.get()
            advice = self._ask_llm(job)
            generated_by_llm = advice is not None
            if advice is None:
                advice = advisor_lib.fallback_advice(
                    job["level"], job["rula_score"], job["contributors"], job["language"])

            msg = ErgoAdvice()
            msg.header = job["header"]
            msg.level = job["level"]
            msg.rula_score = job["rula_score"]
            msg.explanation, msg.recommendation = advice
            msg.generated_by_llm = generated_by_llm
            with self.lock:
                body = self.bodies.get(job["body_id"])
                if body is None:
                    continue  # body left while the model was answering
                body["pub"].publish(msg)
            self.get_logger().info(
                f"Advice [{job['body_id']}] ({'llm' if generated_by_llm else 'template'}): "
                f"{msg.explanation} | {msg.recommendation}")


def main(args=None):
    rclpy.init(args=args)
    node = ErgoAdvisorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
