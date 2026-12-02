import carb

from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
from unitree_sdk2py.idl.std_msgs.msg.dds_ import String_


TOPIC = "rt/isaac_test/ping"
DOMAIN_ID = 1

# Keep a reference to the subscriber so it stays alive.
_subscriber = None


def on_message(message):
    carb.log_info(f"Received on {TOPIC}: {message.data}")


def start_receiver():
    global _subscriber

    if _subscriber is not None:
        carb.log_info("DDS receiver is already running")
        return

    ChannelFactoryInitialize(DOMAIN_ID)

    _subscriber = ChannelSubscriber(TOPIC, String_)
    _subscriber.Init(on_message, 10)

    carb.log_info(f"DDS receiver listening on {TOPIC}, domain {DOMAIN_ID}")


def stop_receiver():
    global _subscriber

    if _subscriber is None:
        carb.log_info("DDS receiver is not running")
        return

    _subscriber.Close()
    _subscriber = None

    carb.log_info("DDS receiver stopped")


# Script Editor: starts the receiver when you run this script.
start_receiver()