"""English replay announcements on the Unitree G1 onboard speaker."""
import sys
from threading import Condition, Thread


def audio_client():
    # The physical runner initializes DDS before its first phase announcement.
    from unitree_sdk2py.g1.audio.g1_audio_client import AudioClient

    client = AudioClient()
    client.SetTimeout(2.0)
    client.Init()
    # The installed SDK doubles this index on each utterance. Zero never advances.
    client.tts_index = 1
    return client


def speak(client, message):
    status = client.TtsMaker(message, 1)  # English speaker
    if status != 0:
        raise RuntimeError(f'G1 audio service returned {status}')


def test_speaker(config):
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize

    ChannelFactoryInitialize(config['domain_id'], config['network_interface'])
    speak(audio_client(), 'This is the robot speaker. English replay voice test.')
    print('The G1 audio service accepted the English test phrase.', flush=True)


class RobotAnnouncements:
    def __init__(self, gesture, *, client_factory=audio_client):
        self.gesture = gesture.replace('-', ' ').replace('_', ' ')
        self.client_factory = client_factory
        self.condition = Condition()
        self.pending = None
        self.closing = False
        self.thread = Thread(target=self._deliver, name='g1-replay-speaker', daemon=True)

    def __enter__(self):
        self.thread.start()
        return self

    def __exit__(self, *exc):
        # The runner has already handled release or Damping. Drain the last prompt.
        with self.condition:
            self.closing = True
            self.condition.notify()
        self.thread.join(timeout=3.0)

    def __call__(self, message):
        print(message, flush=True)
        if message.startswith('Controls:'):
            return  # Detailed key reference stays in the terminal.
        if message.startswith('Regular mode confirmed.'):
            message = f'Ready for {self.gesture}. Check the path. Press Enter to acquire arm control.'
        elif message == 'Starting the recorded trajectory.':
            message = f'Starting {self.gesture}.'
        elif message == 'Closing the replay session.':
            message = 'Replay session ending.'
        with self.condition:
            # If an RPC stalls, a newer phase supersedes a stale instruction.
            self.pending = message
            self.condition.notify()

    def _deliver(self):
        client = None
        while True:
            with self.condition:
                self.condition.wait_for(lambda: self.pending is not None or self.closing)
                if self.pending is None:
                    return
                message, self.pending = self.pending, None
            try:
                if client is None:
                    client = self.client_factory()
                with self.condition:
                    if self.pending is not None:
                        continue  # The operator advanced while the client initialized.
                speak(client, message)
            except Exception as error:
                print(f'G1 speaker failed for "{message}": {error}', file=sys.stderr, flush=True)
                client = None
