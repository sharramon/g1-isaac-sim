from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher
from unitree_sdk2py.idl.std_msgs.msg.dds_ import String_

TOPIC = "rt/isaac_test/ping"
DOMAIN_ID = 1

def main():
    # Join the same DDS domain used by the Unitree simulator.
    ChannelFactoryInitialize(DOMAIN_ID)

    # Publish
    publisher = ChannelPublisher(TOPIC, String_)
    publisher.Init()

    print(f"Publishing on '{TOPIC}' (domain {DOMAIN_ID}). Press Ctrl+C to quit.")

    try:
        while True:
            input()
            message = String_(data="ping")
            publisher.Write(message)
            print(f"Published: {message.data}")
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()