import math
import struct

import usb.core
import usb.util


class DigifaceMixer:
    """Minimal Digiface USB mixer control based on https://github.com/thomas-nelson23/Openface-Mixer."""

    _VENDOR_OUT = 0x40
    _INTERFACE = 1
    _NODES = 2048
    _INPUTS = 32
    _OUTPUTS = 34

    def __init__(self):
        self.dev = usb.core.find(idVendor=0x2A39, idProduct=0x3F8C)
        if self.dev is None:
            raise RuntimeError("RME Digiface USB not found")
        if self.dev.is_kernel_driver_active(self._INTERFACE):
            self.dev.detach_kernel_driver(self._INTERFACE)
        usb.util.claim_interface(self.dev, self._INTERFACE)
        self.nodes = {}
        self.free_nodes = list(range(self._NODES - 1, -1, -1))
        try:
            self._enable_mixer()
            self._reset_matrix()
            for output in range(self._OUTPUTS):
                self._set_output_unity(output)
                self.set(self._INPUTS + output + 1, output + 1, 0)
        except Exception:
            self.close()
            raise

    def _enable_mixer(self):
        self.dev.ctrl_transfer(self._VENDOR_OUT, 18, 0, 0x0100)
        self.dev.ctrl_transfer(self._VENDOR_OUT, 16, 0, 0x0400)

    def _reset_matrix(self):
        self._write_words(0xC000FFFF | node << 16 for node in range(self._NODES))

    def _set_output_unity(self, output):
        self.dev.ctrl_transfer(self._VENDOR_OUT, 21, 0x9000, 0x100 + output)

    @staticmethod
    def _encode_gain(volume_dbfs):
        if isinstance(volume_dbfs, bool) or not isinstance(volume_dbfs, (int, float)):
            raise TypeError("volume_dbfs must be a number")
        if math.isnan(volume_dbfs) or volume_dbfs > 6:
            raise ValueError("volume_dbfs must be at most +6 dBFS")
        linear = 0 if volume_dbfs == float("-inf") else 10 ** (volume_dbfs / 20)
        gain = 0 if linear <= 0 else min(65536, int(linear * 32768 + 0.5))
        return (gain >> 3) | 0x8000 if gain >= 0x4000 else gain

    @classmethod
    def _source_id(cls, input_channel):
        return (input_channel if input_channel < cls._INPUTS else
                0x100 + input_channel - cls._INPUTS)

    def _route_node(self, node, input_channel, output_channel):
        command = (0x40000000 | node << 16 | output_channel << 9
                   | self._source_id(input_channel))
        self._write_words([command])

    def _set_node_gain(self, node, gain):
        self._write_words([node << 16 | gain])

    def _write_words(self, words):
        words = list(words)
        for start in range(0, len(words), 1024):
            data = struct.pack(f"<{min(1024, len(words) - start)}I",
                               *words[start:start + 1024])
            written = self.dev.write(0x0B, data, timeout=500)
            if written != len(data):
                raise IOError("short write to Digiface mixer")

    def set(self, input_channel, output_channel, volume_dbfs):
        # Channel arguments are 1-indexed, like most DAWs, to reduce confusion.
        # Internally, they are 0-indexed.
        input_channel -= 1
        output_channel -= 1
        if (not isinstance(input_channel, int) or isinstance(input_channel, bool)
                or not 0 <= input_channel < self._INPUTS + self._OUTPUTS):
            raise ValueError("input_channel must be 0..31 (inputs) or 32..65 (playback)")
        if (not isinstance(output_channel, int) or isinstance(output_channel, bool)
                or not 0 <= output_channel < self._OUTPUTS):
            raise ValueError("output_channel must be 0..33")
        gain = self._encode_gain(volume_dbfs)
        key = (input_channel, output_channel)
        node = self.nodes.get(key)
        if gain and node is None:
            if not self.free_nodes:
                raise RuntimeError("Digiface mixer has no free crosspoint nodes")
            node = self.free_nodes.pop()
            self._route_node(node, input_channel, output_channel)
            self.nodes[key] = node
        if node is not None:
            self._set_node_gain(node, gain)
            if not gain:
                del self.nodes[key]
                self.free_nodes.append(node)

    def close(self):
        if getattr(self, "dev", None) is not None:
            usb.util.release_interface(self.dev, self._INTERFACE)
            usb.util.dispose_resources(self.dev)
            self.dev = None

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()


if __name__ == "__main__":
    with DigifaceMixer() as mixer:
        # Example: Route input 1 to the headphone outputs
        mixer.set(1, 33, -20)
        mixer.set(1, 34, -20)
        pass

