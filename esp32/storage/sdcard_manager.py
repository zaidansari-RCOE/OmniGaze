"""MicroPython SD-card lifecycle and filesystem helpers for OmniGaze.

No hardware is initialized when this module is imported. Call
``SDCardManager.initialize()`` or ``mount()`` explicitly before file access.
"""

import errno
import machine
import os
import vfs

from config import (
    MICROSD_MOUNT_POINT,
    MICROSD_SPI_CS_PIN,
    MICROSD_SPI_FREQUENCY_HZ,
    MICROSD_SPI_MISO_PIN,
    MICROSD_SPI_MOSI_PIN,
    MICROSD_SPI_SCK_PIN,
    MICROSD_SPI_SLOT,
)


class SDCardManagerError(Exception):
    """Raised when SD-card setup, mounting, or filesystem access fails."""

    def __init__(self, operation, original_error=None):
        self.operation = operation
        self.original_error = original_error
        if original_error is None:
            message = "SD-card operation failed: {}".format(operation)
        else:
            message = "SD-card operation '{}' failed: {}".format(
                operation, original_error
            )
        Exception.__init__(self, message)


class SDCardManager:
    """Manage one SPI-mode SD card and its mounted filesystem."""

    def __init__(self):
        self.mount_point = MICROSD_MOUNT_POINT
        self.slot = MICROSD_SPI_SLOT
        self.frequency = MICROSD_SPI_FREQUENCY_HZ
        self.sd_card = None
        self._mounted = False

        if not isinstance(self.mount_point, str) or not self.mount_point.startswith("/"):
            raise ValueError("SD-card mount point must be an absolute path")
        if self.mount_point != "/" and self.mount_point.endswith("/"):
            self.mount_point = self.mount_point.rstrip("/")
        if type(self.slot) is not int or self.slot not in (2, 3):
            raise ValueError("ESP32-S3 SPI SDCard slot must be 2 or 3")
        if type(self.frequency) is not int or self.frequency <= 0:
            raise ValueError("SD-card SPI frequency must be a positive integer")

    def initialize(self):
        """Create the SDCard block device without mounting its filesystem."""
        if self.sd_card is not None:
            return True

        try:
            self.sd_card = machine.SDCard(
                slot=self.slot,
                sck=MICROSD_SPI_SCK_PIN,
                mosi=MICROSD_SPI_MOSI_PIN,
                miso=MICROSD_SPI_MISO_PIN,
                cs=MICROSD_SPI_CS_PIN,
                freq=self.frequency,
            )
        except OSError as exc:
            self.sd_card = None
            raise SDCardManagerError("initialize SDCard", exc)
        return True

    def mount(self):
        """Initialize if needed and mount the card at the configured path."""
        if self._mounted:
            return True
        if self.sd_card is None:
            self.initialize()

        try:
            vfs.mount(self.sd_card, self.mount_point)
        except OSError as exc:
            raise SDCardManagerError("mount at {}".format(self.mount_point), exc)
        self._mounted = True
        return True

    def unmount(self):
        """Unmount the filesystem and release the block-device reference.

        MicroPython v1.29 documents ``vfs.umount()`` for this lifecycle; the
        SDCard API does not document a separate ``deinit()`` method.
        """
        if not self._mounted:
            return True

        try:
            vfs.umount(self.mount_point)
        except OSError as exc:
            raise SDCardManagerError("unmount {}".format(self.mount_point), exc)

        self._mounted = False
        self.sd_card = None
        return True

    def is_mounted(self):
        """Return whether this manager successfully mounted its card."""
        return self._mounted

    def _require_mounted(self, operation):
        if not self._mounted:
            raise SDCardManagerError(
                operation, ValueError("SD card is not mounted; call mount() first")
            )

    def _path(self, path):
        """Resolve a relative or mount-prefixed path under the SD mount point."""
        if not isinstance(path, str):
            raise TypeError("SD-card paths must be strings")

        path = path.replace("\\", "/")
        if path == self.mount_point:
            resolved = self.mount_point
        elif path.startswith(self.mount_point + "/"):
            resolved = path
        else:
            relative = path.lstrip("/")
            resolved = self.mount_point
            if relative:
                resolved += "/" + relative

        suffix = resolved[len(self.mount_point):]
        for component in suffix.split("/"):
            if component == "..":
                raise ValueError("Path must not escape the SD-card mount point")
        return resolved

    def _filesystem_error(self, operation, exc):
        return SDCardManagerError(operation, exc)

    def list_files(self, directory="/"):
        """Return names in a directory on the mounted card."""
        self._require_mounted("list files")
        resolved = self._path(directory)
        try:
            return os.listdir(resolved)
        except OSError as exc:
            raise self._filesystem_error("list directory {}".format(resolved), exc)

    def create_directory(self, directory):
        """Create one directory; parent directories are not created implicitly."""
        self._require_mounted("create directory")
        resolved = self._path(directory)
        try:
            os.mkdir(resolved)
        except OSError as exc:
            raise self._filesystem_error("create directory {}".format(resolved), exc)
        return True

    def file_exists(self, path):
        """Return whether a regular file exists; report other filesystem errors."""
        self._require_mounted("check file existence")
        resolved = self._path(path)
        try:
            info = os.stat(resolved)
        except OSError as exc:
            error_number = getattr(exc, "errno", None)
            if error_number is None and getattr(exc, "args", None):
                error_number = exc.args[0]
            if error_number == errno.ENOENT:
                return False
            raise self._filesystem_error("check file {}".format(resolved), exc)
        return not (info[0] & 0x4000)  # 0x4000 is the MicroPython directory mode bit.

    def get_file_size(self, path):
        """Return a file's size in bytes without opening or reading its contents."""
        self._require_mounted("get file size")
        resolved = self._path(path)
        try:
            info = os.stat(resolved)
        except OSError as exc:
            raise self._filesystem_error("get size of {}".format(resolved), exc)
        if info[0] & 0x4000:
            raise SDCardManagerError(
                "get size of {}".format(resolved), ValueError("path is a directory")
            )
        return info[6]

    def remove_file(self, path):
        """Remove a file from the mounted card."""
        self._require_mounted("remove file")
        resolved = self._path(path)
        try:
            os.remove(resolved)
        except OSError as exc:
            raise self._filesystem_error("remove file {}".format(resolved), exc)
        return True

    def rename_file(self, old_path, new_path):
        """Rename or move a file, keeping both paths within the SD mount point."""
        self._require_mounted("rename file")
        old_resolved = self._path(old_path)
        new_resolved = self._path(new_path)
        try:
            os.rename(old_resolved, new_resolved)
        except OSError as exc:
            raise self._filesystem_error(
                "rename {} to {}".format(old_resolved, new_resolved), exc
            )
        return True
