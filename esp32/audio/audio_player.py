"""MicroPython WAV player for the OmniGaze MAX98357A I2S amplifier.

Playback is synchronous and reads only bounded PCM chunks from the filesystem.
I2S is initialized explicitly by calling ``initialize()``.
"""

import machine

from config import (
    MAX98357A_I2S_BITS,
    MAX98357A_I2S_BUFFER_SIZE,
    MAX98357A_I2S_CHANNEL_FORMAT,
    MAX98357A_I2S_DIN_PIN,
    MAX98357A_I2S_ID,
    MAX98357A_I2S_LRC_PIN,
    MAX98357A_I2S_SAMPLE_RATE,
    MAX98357A_I2S_BCLK_PIN,
    MAX98357A_PLAYBACK_CHUNK_BYTES,
)


_WAV_HEADER_SIZE = 12
_WAV_FORMAT_SIZE = 16
_PCM_FORMAT_TAG = 1
_SUPPORTED_CHANNELS = (1, 2)
_SUPPORTED_BITS = (16,)


class AudioPlayerError(Exception):
    """Base error for audio initialization and playback failures."""


class AudioFormatError(AudioPlayerError):
    """Raised when a WAV file is malformed or uses an unsupported format."""


class AudioPlaybackError(AudioPlayerError):
    """Raised when filesystem or I2S playback fails."""


class MAX98357APlayer:
    """Stream 16-bit PCM WAV files to a MAX98357A over machine.I2S.

    The configured I2S channel format must match the WAV channel count:
    ``MONO`` requires a mono file and ``STEREO`` requires a stereo file.
    ``play_file`` blocks while writing chunks. ``stop`` requests a stop at the
    next chunk boundary; it does not add asynchronous playback support.
    """

    def __init__(self):
        self.i2s = None
        self._playing = False
        self._stop_requested = False
        self._sample_rate = MAX98357A_I2S_SAMPLE_RATE
        self._bits = MAX98357A_I2S_BITS
        self._channel_format = MAX98357A_I2S_CHANNEL_FORMAT
        self._buffer_size = MAX98357A_I2S_BUFFER_SIZE
        self._chunk_bytes = MAX98357A_PLAYBACK_CHUNK_BYTES

        if type(MAX98357A_I2S_ID) is not int or MAX98357A_I2S_ID < 0:
            raise ValueError("I2S peripheral ID must be a non-negative integer")
        if type(self._sample_rate) is not int or self._sample_rate <= 0:
            raise ValueError("I2S sample rate must be a positive integer")
        if self._bits not in _SUPPORTED_BITS:
            raise ValueError("Only 16-bit PCM WAV playback is currently supported")
        if self._channel_format not in ("MONO", "STEREO"):
            raise ValueError("I2S channel format must be 'MONO' or 'STEREO'")
        if type(self._buffer_size) is not int or self._buffer_size <= 0:
            raise ValueError("I2S buffer size must be a positive integer")
        if type(self._chunk_bytes) is not int or self._chunk_bytes <= 0:
            raise ValueError("Playback chunk size must be a positive integer")

    def initialize(self):
        """Initialize the configured I2S transmitter, without touching pins earlier."""
        if self.i2s is not None:
            return True

        i2s_type = getattr(machine, "I2S", None)
        if i2s_type is None:
            raise AudioPlayerError(
                "machine.I2S is unavailable in this MicroPython firmware"
            )

        format_value = (
            i2s_type.MONO
            if self._channel_format == "MONO"
            else i2s_type.STEREO
        )
        try:
            self.i2s = i2s_type(
                MAX98357A_I2S_ID,
                sck=machine.Pin(MAX98357A_I2S_BCLK_PIN),
                ws=machine.Pin(MAX98357A_I2S_LRC_PIN),
                sd=machine.Pin(MAX98357A_I2S_DIN_PIN),
                mode=i2s_type.TX,
                bits=self._bits,
                format=format_value,
                rate=self._sample_rate,
                ibuf=self._buffer_size,
            )
        except Exception as exc:
            self.i2s = None
            raise AudioPlayerError("Could not initialize machine.I2S: {}".format(exc))
        return True

    @staticmethod
    def _read_exact(file_obj, size, description):
        """Read a small fixed-size WAV structure or report a truncated file."""
        data = bytearray(size)
        offset = 0
        while offset < size:
            part = file_obj.read(size - offset)
            if not part:
                break
            data[offset:offset + len(part)] = part
            offset += len(part)
        if offset != size:
            raise AudioFormatError("Truncated WAV file while reading {}".format(description))
        return bytes(data)

    def _parse_wav(self, file_obj):
        """Locate fmt/data chunks respecting RIFF sizes and odd-byte padding."""
        file_obj.seek(0)
        header = self._read_exact(file_obj, _WAV_HEADER_SIZE, "RIFF header")
        if header[0:4] != b"RIFF" or header[8:12] != b"WAVE":
            raise AudioFormatError("File is not a RIFF/WAVE file")

        riff_size = self._u32le(header, 4)
        riff_end = 8 + riff_size
        file_obj.seek(0, 2)
        file_size = file_obj.tell()
        if riff_end < _WAV_HEADER_SIZE or riff_end > file_size:
            raise AudioFormatError("Invalid or truncated RIFF chunk size")
        file_obj.seek(_WAV_HEADER_SIZE)

        fmt = None
        data_position = None
        data_size = None
        while file_obj.tell() < riff_end:
            remaining = riff_end - file_obj.tell()
            if remaining < 8:
                raise AudioFormatError("Incomplete WAV chunk header")
            chunk_header = self._read_exact(file_obj, 8, "chunk header")
            chunk_id = chunk_header[0:4]
            chunk_size = self._u32le(chunk_header, 4)
            chunk_start = file_obj.tell()
            chunk_end = chunk_start + chunk_size
            padded_end = chunk_end + (chunk_size & 1)
            if chunk_end > riff_end or padded_end > riff_end:
                raise AudioFormatError("WAV chunk extends beyond the RIFF boundary")

            if chunk_id == b"fmt " and fmt is None:
                if chunk_size < _WAV_FORMAT_SIZE:
                    raise AudioFormatError("WAV fmt chunk is shorter than 16 bytes")
                fmt_data = self._read_exact(file_obj, _WAV_FORMAT_SIZE, "fmt chunk")
                fmt = {
                    "format_tag": self._u16le(fmt_data, 0),
                    "channels": self._u16le(fmt_data, 2),
                    "sample_rate": self._u32le(fmt_data, 4),
                    "byte_rate": self._u32le(fmt_data, 8),
                    "block_align": self._u16le(fmt_data, 12),
                    "bits": self._u16le(fmt_data, 14),
                }
            elif chunk_id == b"data" and data_position is None:
                data_position = chunk_start
                data_size = chunk_size

            # Seeking over unneeded chunks keeps memory independent of file size.
            file_obj.seek(padded_end)

        if fmt is None:
            raise AudioFormatError("WAV file has no fmt chunk")
        if data_position is None:
            raise AudioFormatError("WAV file has no data chunk")
        if fmt["format_tag"] != _PCM_FORMAT_TAG:
            raise AudioFormatError("Only uncompressed PCM WAV files are supported")
        if fmt["bits"] not in _SUPPORTED_BITS or fmt["bits"] != self._bits:
            raise AudioFormatError("WAV bit depth must be 16-bit PCM")
        if fmt["channels"] not in _SUPPORTED_CHANNELS:
            raise AudioFormatError("WAV channel count must be mono or stereo")

        expected_channels = 1 if self._channel_format == "MONO" else 2
        if fmt["channels"] != expected_channels:
            raise AudioFormatError(
                "WAV has {} channel(s), but I2S is configured for {}".format(
                    fmt["channels"], self._channel_format
                )
            )
        if fmt["sample_rate"] != self._sample_rate:
            raise AudioFormatError(
                "WAV sample rate {} Hz does not match configured I2S rate {} Hz".format(
                    fmt["sample_rate"], self._sample_rate
                )
            )

        expected_align = fmt["channels"] * (fmt["bits"] // 8)
        if fmt["block_align"] != expected_align:
            raise AudioFormatError("WAV block alignment is inconsistent with its format")
        if fmt["byte_rate"] != fmt["sample_rate"] * expected_align:
            raise AudioFormatError("WAV byte rate is inconsistent with its format")
        if data_size % expected_align:
            raise AudioFormatError("WAV data size ends in a partial audio frame")

        file_obj.seek(data_position)
        return data_size, expected_align

    @staticmethod
    def _u16le(data, offset):
        return data[offset] | (data[offset + 1] << 8)

    @staticmethod
    def _u32le(data, offset):
        return (
            data[offset]
            | (data[offset + 1] << 8)
            | (data[offset + 2] << 16)
            | (data[offset + 3] << 24)
        )

    def _write_all(self, data):
        """Handle any partial I2S writes without copying the full WAV payload."""
        offset = 0
        view = memoryview(data)
        while offset < len(data):
            try:
                written = self.i2s.write(view[offset:])
            except Exception as exc:
                raise AudioPlaybackError("I2S write failed: {}".format(exc))
            if written is None or written <= 0 or written > len(data) - offset:
                raise AudioPlaybackError("I2S returned an invalid write count")
            offset += written

    def play_file(self, file_path):
        """Play a matching 16-bit PCM WAV file from a normal filesystem path.

        Returns ``True`` when the whole file is submitted, or ``False`` if a
        stop request was observed between chunks. The file is always closed.
        """
        if self.i2s is None:
            raise AudioPlayerError("Call initialize() before playing audio")
        if self._playing:
            raise AudioPlayerError("Audio playback is already in progress")

        try:
            file_obj = open(file_path, "rb")
        except OSError as exc:
            raise AudioPlaybackError("Could not open WAV file '{}': {}".format(file_path, exc))

        failure = None
        self._playing = True
        self._stop_requested = False
        try:
            data_size, block_align = self._parse_wav(file_obj)
            chunk_capacity = self._chunk_bytes - (self._chunk_bytes % block_align)
            if chunk_capacity <= 0:
                raise AudioPlayerError("Playback chunk size is smaller than one audio frame")

            buffer = bytearray(chunk_capacity)
            remaining = data_size
            while remaining > 0:
                if self._stop_requested:
                    return False
                wanted = min(chunk_capacity, remaining)
                wanted -= wanted % block_align
                received = 0
                while received < wanted:
                    part = file_obj.read(wanted - received)
                    if not part:
                        raise AudioFormatError("WAV data chunk is truncated")
                    buffer[received:received + len(part)] = part
                    received += len(part)
                self._write_all(memoryview(buffer)[:received])
                remaining -= received
            return True
        except Exception as exc:
            failure = exc
            if isinstance(exc, AudioPlayerError):
                raise
            raise AudioPlaybackError("WAV playback failed: {}".format(exc))
        finally:
            self._playing = False
            self._stop_requested = False
            try:
                file_obj.close()
            except OSError as exc:
                if failure is None:
                    raise AudioPlaybackError("Could not close WAV file: {}".format(exc))

    def stop(self):
        """Request playback to stop after the current bounded chunk completes."""
        if not self._playing:
            return False
        self._stop_requested = True
        return True

    def deinitialize(self):
        """Deinitialize I2S and release the peripheral handle."""
        if self.i2s is None:
            return True
        if self._playing:
            raise AudioPlayerError("Request stop and wait for playback to finish first")
        i2s = self.i2s
        try:
            i2s.deinit()
        except Exception as exc:
            raise AudioPlayerError("Could not deinitialize machine.I2S: {}".format(exc))
        self.i2s = None
        return True
