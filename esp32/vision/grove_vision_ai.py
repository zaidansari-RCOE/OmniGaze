"""MicroPython UART driver for the OmniGaze Grove Vision AI V2.

The module speaks the SSCMA-Micro ASCII AT protocol. Its UART is opened only
when initialize() is called. JSON replies are framed as CR + JSON + LF and may
arrive in partial UART reads, so unread fragments remain buffered.
"""

try:
    import ujson as json
except ImportError:
    import json

from machine import Pin, UART
from time import sleep_ms, ticks_ms, ticks_diff

from config import (
    VISION_AI_COMMAND_TERMINATOR,
    VISION_AI_COMMAND_TIMEOUT_MS,
    VISION_AI_INFERENCE_TIMEOUT_MS,
    VISION_AI_MAX_LOG_QUEUE,
    VISION_AI_MAX_RESPONSE_BYTES,
    VISION_AI_MAX_RESPONSE_QUEUE,
    VISION_AI_UART_BAUDRATE,
    VISION_AI_UART_BITS,
    VISION_AI_UART_ID,
    VISION_AI_UART_PARITY,
    VISION_AI_UART_RX_BUFFER_SIZE,
    VISION_AI_UART_RX_PIN,
    VISION_AI_UART_STOP,
    VISION_AI_UART_TIMEOUT_CHAR_MS,
    VISION_AI_UART_TIMEOUT_MS,
    VISION_AI_UART_TX_PIN,
)


_RESPONSE_PREFIX = b"\r{"
_DEFAULT_READ_CHUNK_SIZE = 1024
_MAX_COMMAND_BYTES = 4095


class VisionAIError(Exception):
    """Base error for Grove Vision AI V2 communication and protocol failures."""


class VisionAITimeoutError(VisionAIError):
    """Raised when a command or inference response misses its deadline."""


class VisionAICommunicationError(VisionAIError):
    """Raised when UART setup, reads, or writes fail."""


class VisionAIProtocolError(VisionAIError):
    """Raised when an SSCMA response is malformed or has an invalid schema."""


class VisionAIQueueOverflowError(VisionAIError):
    """Raised when a response or log queue is full; no queued item is evicted."""


class GroveVisionAI:
    """Control an onboard-inference Grove Vision AI V2 over a shared UART.

    Args:
        class_names: Optional mapping from numeric model target IDs to labels.
        command_terminator: ``b"\\r"`` (protocol default) or ``b"\\r\\n"``.

    Response type 0 is an operation response, type 1 an event, and type 2 a
    log. Unmatched structured responses and raw log lines are retained for
    later retrieval. Use one command/inference transaction at a time.
    """

    def __init__(self, class_names=None, command_terminator=None):
        self.class_names = class_names if class_names is not None else {}
        self.command_terminator = (
            VISION_AI_COMMAND_TERMINATOR
            if command_terminator is None
            else command_terminator
        )
        if self.command_terminator not in (b"\r", b"\r\n"):
            raise ValueError("command_terminator must be b'\\r' or b'\\r\\n'")

        self.uart = None
        self._rx_buffer = bytearray()
        # Entries are (arrival_sequence, parsed_response, wire_size) tuples.
        self._responses = []
        # Log entries are (arrival_sequence, (kind, payload), wire_size) tuples.
        self._logs = []
        self._pending_item = None
        self._arrival_sequence = 0
        self._busy = False
        self._stream_synchronized = True
        self._unsynchronized_reason = None
        self._oversized_input = False

        if (
            VISION_AI_MAX_RESPONSE_BYTES <= 0
            or VISION_AI_MAX_RESPONSE_QUEUE <= 0
            or VISION_AI_MAX_LOG_QUEUE <= 0
        ):
            raise ValueError("Vision AI buffer and queue limits must be positive")

    def initialize(self):
        """Open the configured MicroPython UART; does not send an AT command."""
        if self.uart is not None:
            return True
        try:
            self.uart = UART(
                VISION_AI_UART_ID,
                baudrate=VISION_AI_UART_BAUDRATE,
                bits=VISION_AI_UART_BITS,
                parity=VISION_AI_UART_PARITY,
                stop=VISION_AI_UART_STOP,
                tx=Pin(VISION_AI_UART_TX_PIN),
                rx=Pin(VISION_AI_UART_RX_PIN),
                rxbuf=VISION_AI_UART_RX_BUFFER_SIZE,
                timeout=VISION_AI_UART_TIMEOUT_MS,
                timeout_char=VISION_AI_UART_TIMEOUT_CHAR_MS,
            )
        except Exception as exc:
            self.uart = None
            raise VisionAICommunicationError(
                "Could not initialize Grove Vision AI UART: {}".format(exc)
            )
        return True

    def _require_initialized(self):
        if self.uart is None:
            raise VisionAIError("Call initialize() before using the UART")

    @staticmethod
    def _command_bytes(command):
        if isinstance(command, str):
            try:
                command = command.encode("ascii")
            except (UnicodeError, AttributeError) as exc:
                raise ValueError("AT commands must contain ASCII characters: {}".format(exc))
        elif not isinstance(command, bytes):
            raise TypeError("command must be an ASCII string or bytes")

        if b"\r" in command or b"\n" in command:
            raise ValueError("Pass the AT command without a line terminator")
        return command

    def _write_command(self, command):
        command = self._command_bytes(command)
        packet = command + self.command_terminator
        if len(packet) > _MAX_COMMAND_BYTES:
            raise VisionAIProtocolError("AT command exceeds the documented length limit")

        deadline_start = ticks_ms()
        sent = 0
        while sent < len(packet):
            if ticks_diff(ticks_ms(), deadline_start) >= VISION_AI_COMMAND_TIMEOUT_MS:
                raise VisionAITimeoutError("UART write timed out before the command was complete")
            try:
                written = self.uart.write(packet[sent:])
            except (OSError, ValueError) as exc:
                raise VisionAICommunicationError("UART write failed: {}".format(exc))

            if written is None or written == 0:
                if ticks_diff(ticks_ms(), deadline_start) >= VISION_AI_COMMAND_TIMEOUT_MS:
                    raise VisionAITimeoutError("UART write timed out before the command was complete")
                sleep_ms(1)
                continue
            if written < 0 or written > len(packet) - sent:
                raise VisionAICommunicationError("UART returned an invalid write count")
            sent += written
            if ticks_diff(ticks_ms(), deadline_start) >= VISION_AI_COMMAND_TIMEOUT_MS:
                raise VisionAITimeoutError("UART write timed out before the command was complete")

        return sent

    def send_command(self, command):
        """Transmit an ASCII AT command, appending the configured terminator.

        This method only writes; use read_response() or invoke_once() to
        receive and classify the resulting response messages.
        """
        self._require_initialized()
        if self._busy:
            raise VisionAIError("Another Grove Vision AI command is in progress")
        self._require_synchronized()
        return self._write_command(command)

    def _require_synchronized(self):
        if not self._stream_synchronized:
            raise VisionAIProtocolError(
                "Vision AI communication stream requires recovery: {}".format(
                    self._unsynchronized_reason
                )
            )

    @staticmethod
    def _validate_timeout(timeout_ms, allow_zero=False):
        if type(timeout_ms) is not int or timeout_ms < 0:
            raise ValueError("timeout_ms must be a finite integer number of milliseconds")
        if timeout_ms == 0 and not allow_zero:
            raise ValueError("timeout_ms must be positive")

    def _mark_unsynchronized(self, reason, oversized=False):
        self._stream_synchronized = False
        self._unsynchronized_reason = reason
        if oversized:
            self._oversized_input = True

    def _raise_oversized(self, message):
        self._mark_unsynchronized(message, oversized=True)
        raise VisionAIProtocolError(message + "; data retained until recover()")

    def _extract_next_item(self):
        """Return one framed JSON object or raw log line; retain incomplete data."""
        while self._rx_buffer:
            start = self._rx_buffer.find(_RESPONSE_PREFIX)
            if start < 0:
                newline = self._rx_buffer.find(b"\n")
                if newline >= 0:
                    if newline + 1 > VISION_AI_MAX_RESPONSE_BYTES:
                        self._raise_oversized("Unframed UART log exceeded the configured limit")
                    raw_line = bytes(self._rx_buffer[:newline + 1])
                    del self._rx_buffer[:newline + 1]
                    return ("raw_log", raw_line, len(raw_line))
                # A trailing CR could be the first byte of a fragmented frame.
                if len(self._rx_buffer) > VISION_AI_MAX_RESPONSE_BYTES:
                    self._raise_oversized("Unframed UART data exceeded the configured limit")
                return None

            if start > 0:
                raw_prefix = bytes(self._rx_buffer[:start])
                if len(raw_prefix) > VISION_AI_MAX_RESPONSE_BYTES:
                    self._raise_oversized("Unframed UART log exceeded the configured limit")
                del self._rx_buffer[:start]
                return ("raw_log", raw_prefix, len(raw_prefix))

            # Find the end of the top-level JSON object. Braces inside strings
            # do not affect nesting depth; escaped quotes are handled as well.
            depth = 0
            in_string = False
            escaped = False
            close_index = -1
            for index in range(1, len(self._rx_buffer)):
                value = self._rx_buffer[index]
                if in_string:
                    if escaped:
                        escaped = False
                    elif value == 0x5C:  # backslash
                        escaped = True
                    elif value == 0x22:  # quote
                        in_string = False
                    continue

                if value == 0x22:
                    in_string = True
                elif value == 0x7B:  # {
                    depth += 1
                elif value == 0x7D:  # }
                    depth -= 1
                    if depth < 0:
                        raise VisionAIProtocolError("Unexpected closing brace in UART response")
                    if depth == 0:
                        close_index = index
                        break

            if close_index < 0:
                if len(self._rx_buffer) > VISION_AI_MAX_RESPONSE_BYTES:
                    self._raise_oversized("Incomplete SSCMA response exceeded the configured limit")
                return None

            # SSCMA specifies LF after the JSON body. Accept CRLF as a tolerant
            # response ending while leaving command termination configurable.
            end_index = close_index + 1
            if len(self._rx_buffer) <= end_index:
                return None
            if self._rx_buffer[end_index] == 0x0D:
                if len(self._rx_buffer) <= end_index + 1:
                    return None
                if self._rx_buffer[end_index + 1] != 0x0A:
                    raise VisionAIProtocolError("Malformed SSCMA response terminator")
                frame_end = end_index + 2
            elif self._rx_buffer[end_index] == 0x0A:
                frame_end = end_index + 1
            else:
                raise VisionAIProtocolError("SSCMA JSON response is not followed by LF")

            if frame_end > VISION_AI_MAX_RESPONSE_BYTES:
                self._raise_oversized("Complete SSCMA response exceeded the configured limit")
            json_bytes = bytes(self._rx_buffer[1:close_index + 1])
            try:
                response = json.loads(json_bytes.decode("utf-8"))
            except (ValueError, UnicodeError) as exc:
                raise VisionAIProtocolError("Invalid JSON in SSCMA response: {}".format(exc))
            if not isinstance(response, dict):
                raise VisionAIProtocolError("SSCMA response JSON must be an object")
            if type(response.get("type")) is not int or not isinstance(
                response.get("name"), str
            ):
                raise VisionAIProtocolError("SSCMA response is missing type or name")
            if response["type"] not in (0, 1, 2):
                raise VisionAIProtocolError("SSCMA response has an unknown type")
            del self._rx_buffer[:frame_end]
            return ("response", response, frame_end)

        return None

    def _service_uart(self):
        """Read available bytes and queue every complete frame without dropping tails."""
        self._require_initialized()
        if self._oversized_input:
            raise VisionAIProtocolError(
                "Oversized UART input is retained; call recover() before receiving more"
            )
        try:
            while True:
                if self._pending_item is not None:
                    item = self._pending_item
                    self._pending_item = None
                    try:
                        self._store_item(item)
                    except VisionAIQueueOverflowError:
                        self._pending_item = item
                        raise

                item = self._extract_next_item()
                if item is not None:
                    try:
                        self._store_item(item)
                    except VisionAIQueueOverflowError:
                        self._pending_item = item
                        raise
                    continue

                available = self.uart.any()
                if available <= 0:
                    break
                remaining = VISION_AI_MAX_RESPONSE_BYTES - len(self._rx_buffer)
                if remaining <= 0:
                    self._raise_oversized("UART input exceeded the configured response/log limit")
                chunk = self.uart.read(
                    min(available, _DEFAULT_READ_CHUNK_SIZE, remaining)
                )
                if chunk is None:
                    break
                if not chunk:
                    break
                self._rx_buffer.extend(chunk)
        except (OSError, ValueError) as exc:
            raise VisionAICommunicationError("UART read failed: {}".format(exc))

    def _store_item(self, item):
        kind, payload, wire_size = item
        is_log = kind == "raw_log" or payload.get("type") == 2
        if is_log:
            if len(self._logs) >= VISION_AI_MAX_LOG_QUEUE:
                raise VisionAIQueueOverflowError(
                    "Vision AI log queue is full; unmatched log data is retained"
                )
        elif len(self._responses) >= VISION_AI_MAX_RESPONSE_QUEUE:
            raise VisionAIQueueOverflowError(
                "Vision AI response queue is full; unmatched response is retained"
            )

        self._arrival_sequence += 1
        if kind == "raw_log":
            self._logs.append((self._arrival_sequence, (kind, payload), wire_size))
        elif payload.get("type") == 2:
            self._logs.append((self._arrival_sequence, (kind, payload), wire_size))
        else:
            self._responses.append((self._arrival_sequence, payload, wire_size))

    def _take_response(self, response_type=None, name=None, after_sequence=-1):
        candidate = None
        for index, entry in enumerate(self._responses):
            sequence, response, _ = entry
            if sequence <= after_sequence:
                continue
            if response_type is not None and response.get("type") != response_type:
                continue
            if name is not None and response.get("name") != name:
                continue
            candidate = (sequence, "responses", index, response)
            break

        if response_type in (None, 2):
            for index, entry in enumerate(self._logs):
                sequence, (kind, payload), _ = entry
                if kind != "response" or sequence <= after_sequence:
                    continue
                if response_type is not None and payload.get("type") != response_type:
                    continue
                if name is not None and payload.get("name") != name:
                    continue
                if candidate is None or sequence < candidate[0]:
                    candidate = (sequence, "logs", index, payload)
                break

        if candidate is None:
            return None
        sequence, queue_name, index, response = candidate
        if queue_name == "responses":
            del self._responses[index]
        else:
            del self._logs[index]
        return sequence, response

    def _wait_for_response(self, response_type, name, timeout_ms, after_sequence):
        self._validate_timeout(timeout_ms)
        start = ticks_ms()
        while True:
            entry = self._take_response(response_type, name, after_sequence)
            if entry is not None:
                return entry
            self._service_uart()
            entry = self._take_response(response_type, name, after_sequence)
            if entry is not None:
                return entry
            if ticks_diff(ticks_ms(), start) >= timeout_ms:
                raise VisionAITimeoutError(
                    "Timed out waiting for response type {} named {}".format(
                        response_type, name
                    )
                )
            sleep_ms(1)

    def read_response(self, timeout_ms=VISION_AI_COMMAND_TIMEOUT_MS):
        """Return the next structured response, preserving any unmatched replies."""
        self._require_initialized()
        return self._wait_for_response(None, None, timeout_ms, -1)[1]

    def get_next_event(self, timeout_ms=VISION_AI_COMMAND_TIMEOUT_MS):
        """Return the next type-1 event, leaving other replies queued."""
        self._require_initialized()
        return self._wait_for_response(1, None, timeout_ms, -1)[1]

    def get_next_log(self, timeout_ms=0):
        """Return a structured type-2 log or a raw UART log line.

        A zero timeout performs a non-blocking check and returns ``None`` when
        no log is currently available.
        """
        self._require_initialized()
        self._validate_timeout(timeout_ms, allow_zero=True)
        start = ticks_ms()
        while True:
            if self._logs:
                _, (kind, payload), _ = self._logs.pop(0)
                if kind == "raw_log":
                    return {"type": 2, "raw": payload}
                return payload
            self._service_uart()
            if self._logs:
                _, (kind, payload), _ = self._logs.pop(0)
                if kind == "raw_log":
                    return {"type": 2, "raw": payload}
                return payload
            if timeout_ms == 0 or ticks_diff(ticks_ms(), start) >= timeout_ms:
                return None
            sleep_ms(1)

    def recover(self, device_idle_confirmed=False, quiet_ms=100, timeout_ms=2000):
        """Drain and explicitly discard stale stream data after external resync.

        The SSCMA AT protocol has no request ID in this driver, so the caller
        must first ensure the module is idle (for example, after an external
        reset or after confirming the prior operation has ended). This method
        drains UART input until it has been quiet for ``quiet_ms`` or the
        finite ``timeout_ms`` expires. Internal buffered/queued data is cleared
        only after the quiet interval succeeds. The returned byte and item
        counts make every discard visible.

        If the quiet interval is not reached, the stream remains unsynchronized
        and the result reports only UART bytes already drained.
        """
        self._require_initialized()
        if device_idle_confirmed is not True:
            raise VisionAIError(
                "Confirm the module is idle or externally reset before recover()"
            )
        self._validate_timeout(quiet_ms)
        self._validate_timeout(timeout_ms)
        if quiet_ms > timeout_ms:
            raise ValueError("Require 0 < quiet_ms <= timeout_ms")

        start = ticks_ms()
        last_data = start
        uart_bytes = 0
        try:
            while ticks_diff(ticks_ms(), start) < timeout_ms:
                available = self.uart.any()
                if available > 0:
                    chunk = self.uart.read(min(available, _DEFAULT_READ_CHUNK_SIZE))
                    if chunk:
                        uart_bytes += len(chunk)
                        last_data = ticks_ms()
                        continue
                if ticks_diff(ticks_ms(), last_data) >= quiet_ms:
                    break
                sleep_ms(1)
        except (OSError, ValueError) as exc:
            error = VisionAICommunicationError(
                "UART recovery read failed after draining {} bytes; internal data retained: {}".format(
                    uart_bytes, exc
                )
            )
            raise error

        quiet_reached = ticks_diff(ticks_ms(), last_data) >= quiet_ms
        if not quiet_reached:
            return {
                "uart_bytes_discarded": uart_bytes,
                "buffered_bytes_retained": len(self._rx_buffer),
                "queued_responses_retained": len(self._responses),
                "queued_logs_retained": len(self._logs),
                "pending_items_retained": 1 if self._pending_item is not None else 0,
                "recovered": False,
            }

        counts = self._discard_counts()
        counts["uart_bytes_discarded"] = uart_bytes
        counts["recovered"] = True
        self._rx_buffer = bytearray()
        self._responses = []
        self._logs = []
        self._pending_item = None
        self._oversized_input = False
        self._stream_synchronized = True
        self._unsynchronized_reason = None
        return counts

    def _discard_counts(self):
        response_count = len(self._responses)
        response_bytes = sum(entry[2] for entry in self._responses)
        log_count = len(self._logs)
        log_bytes = sum(entry[2] for entry in self._logs)
        if self._pending_item is not None:
            kind, payload, wire_size = self._pending_item
            if kind == "raw_log" or payload.get("type") == 2:
                log_count += 1
                log_bytes += wire_size
            else:
                response_count += 1
                response_bytes += wire_size
        return {
            "buffered_bytes_discarded": len(self._rx_buffer),
            "queued_responses_discarded": response_count,
            "queued_response_bytes_discarded": response_bytes,
            "queued_logs_discarded": log_count,
            "queued_log_bytes_discarded": log_bytes,
        }

    def set_class_names(self, mapping):
        """Set an application-supplied mapping of numeric target IDs to labels."""
        if not isinstance(mapping, dict):
            raise TypeError("mapping must be a dictionary of target IDs to names")
        self.class_names = mapping

    def _parse_inference_event(self, event):
        if event.get("type") != 1 or event.get("name") != "INVOKE":
            raise VisionAIProtocolError("Expected an INVOKE event response")
        if event.get("code") != 0:
            raise VisionAIError(
                "INVOKE inference event reported device code {}".format(event.get("code"))
            )
        data = event.get("data")
        if not isinstance(data, dict):
            raise VisionAIProtocolError("INVOKE event data must be an object")

        detections = []
        boxes = data.get("boxes", [])
        if not isinstance(boxes, list):
            raise VisionAIProtocolError("INVOKE boxes must be an array")
        for index, box in enumerate(boxes):
            if not isinstance(box, list) or len(box) != 6:
                raise VisionAIProtocolError(
                    "Detection {} must contain [x, y, w, h, score, target]".format(index)
                )
            target = box[5]
            if not isinstance(target, int) or isinstance(target, bool):
                raise VisionAIProtocolError("Detection target ID must be an integer")
            for field_name, value in zip(("x", "y", "w", "h", "score"), box[:5]):
                if not isinstance(value, (int, float)) or isinstance(value, bool):
                    raise VisionAIProtocolError(
                        "Detection {} {} must be numeric".format(index, field_name)
                    )
            detections.append({
                "x": box[0],
                "y": box[1],
                "w": box[2],
                "h": box[3],
                "score": box[4],
                "target": target,
                "class_name": self.class_names.get(target),
            })

        classifications = []
        classes = data.get("classes", [])
        if not isinstance(classes, list):
            raise VisionAIProtocolError("INVOKE classes must be an array")
        for index, item in enumerate(classes):
            if not isinstance(item, list) or len(item) != 2:
                raise VisionAIProtocolError(
                    "Classification {} must contain [score, target]".format(index)
                )
            target = item[1]
            if not isinstance(target, int) or isinstance(target, bool):
                raise VisionAIProtocolError("Classification target ID must be an integer")
            if not isinstance(item[0], (int, float)) or isinstance(item[0], bool):
                raise VisionAIProtocolError(
                    "Classification {} score must be numeric".format(index)
                )
            classifications.append({
                "score": item[0],
                "target": target,
                "class_name": self.class_names.get(target),
            })

        return {
            "count": data.get("count"),
            "perf": data.get("perf"),
            "detections": detections,
            "classifications": classifications,
            "raw": event,
        }

    def invoke_once(self, timeout_ms=VISION_AI_INFERENCE_TIMEOUT_MS):
        """Request one onboard inference and return parsed detection/classification data.

        Sends the documented ``AT+INVOKE=1,0,1`` command, then waits for both
        its type-0 operation response and type-1 INVOKE event. Unmatched events
        and logs remain queued. Scores and coordinates are returned unchanged.
        """
        self._require_initialized()
        self._require_synchronized()
        self._validate_timeout(timeout_ms)
        if self._busy:
            raise VisionAIError("Another Grove Vision AI command is in progress")

        self._service_uart()
        # Do not risk associating a pre-existing fragmented response with this
        # new invocation. Leave it intact and let the caller retrieve more data.
        if self._response_prefix_pending():
            raise VisionAIProtocolError(
                "A partial prior response is buffered; it was retained and no command was sent"
            )

        start_sequence = self._arrival_sequence
        self._busy = True
        try:
            self._write_command("AT+INVOKE=1,0,1")
            _, operation = self._wait_for_response(
                0, "INVOKE", VISION_AI_COMMAND_TIMEOUT_MS, start_sequence
            )
            code = operation.get("code")
            if code != 0:
                raise VisionAIError(
                    "INVOKE operation was rejected with device code {}".format(code)
                )

            _, event = self._wait_for_response(1, "INVOKE", timeout_ms, start_sequence)
            return self._parse_inference_event(event)
        except VisionAIError as exc:
            self._mark_unsynchronized(
                "invoke_once did not complete; a late response may still arrive ({})".format(exc)
            )
            raise
        finally:
            self._busy = False

    def _response_prefix_pending(self):
        """Whether an unfinished frame prefix remains in the receive buffer."""
        return (
            self._rx_buffer.find(_RESPONSE_PREFIX) >= 0
            or self._rx_buffer.endswith(b"\r")
        )
