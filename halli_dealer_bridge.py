"""Forward a Galaxy Book ROS 2 card-release event to the Halli Galli Judge."""

import argparse
import json
from urllib.error import HTTPError
from urllib.request import Request, urlopen


def forward_open(url, game_id, message):
    event = json.loads(message)
    if not isinstance(event, dict) or event.get("event") != "Open":
        raise ValueError('Expected {"event":"Open","deal_seq":1,"slot":"A"}.')
    if event.get("game_id", game_id) != game_id:
        raise ValueError("Dealer Open belongs to a different game.")
    data = {"game_id": game_id, "event": "Open", "deal_seq": event["deal_seq"], "slot": event["slot"]}
    request = Request(url.rstrip("/") + "/v1/dealer-open", data=json.dumps(data).encode(),
                      headers={"Content-Type": "application/json"})
    for attempt in range(2):
        try:
            with urlopen(request, timeout=2) as reply:
                return json.load(reply)
        except HTTPError:
            raise
        except OSError:
            if attempt == 1:
                raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--judge-url", default="http://127.0.0.1:18011")
    parser.add_argument("--game-id", required=True)
    parser.add_argument("--topic", default="/halli/dealer_event", help="ROS 2 std_msgs/msg/String topic")
    args = parser.parse_args()

    import rclpy
    from std_msgs.msg import String

    rclpy.init()
    node = rclpy.create_node("halli_dealer_bridge")
    log = node.get_logger()

    def receive(message):
        try:
            event = forward_open(args.judge_url, args.game_id, message.data)
            log.info(f"4090 accepted Open for deal {event['deal_seq']} slot {event['slot']}")
        except (OSError, ValueError, KeyError) as exc:
            log.error(f"Could not forward dealer Open: {exc}")

    node.create_subscription(String, args.topic, receive, 10)
    log.info(f"Forwarding dealer events on {args.topic} for game {args.game_id}")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
