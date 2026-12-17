"""Microphone -> Whisper -> /voice_command.

Needs: pip install openai-whisper sounddevice
"""
import threading

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from .run import run

RATE = 16000


class WhisperNode(Node):
    def __init__(self):
        super().__init__('whisper_node')
        self.seconds = self.declare_parameter('chunk_seconds', 3.0).value
        self.min_rms = self.declare_parameter('min_rms', 0.01).value
        language = self.declare_parameter('language', '').value
        self.language = language or None               # None = Whisper detects it
        model = self.declare_parameter('model', 'base').value

        import sounddevice
        import whisper
        self.audio = sounddevice
        self.model = whisper.load_model(model)

        self.pub = self.create_publisher(String, 'voice_command', 10)
        threading.Thread(target=self.listen, daemon=True).start()
        self.get_logger().info('Listening.')

    def listen(self):
        while rclpy.ok():
            sound = self.audio.rec(int(RATE * self.seconds), samplerate=RATE, channels=1,
                                   dtype='float32', blocking=True).flatten()
            if np.sqrt(np.mean(sound**2)) < self.min_rms:
                continue                               # silence
            text = self.model.transcribe(sound, language=self.language, fp16=False)['text'].strip()
            if text:
                self.pub.publish(String(data=text))


def main():
    run(WhisperNode)
