"""Fetches what the motion sensor and the cameras recorded, for all 36 flights: 570 MB, without the 10 GB of camera images.

    python3 fetch.py <folder>

It reads single files out of the zip archives that the authors publish on GitHub, by asking the server for parts of them.
"""
import io
import os
import re
import subprocess
import sys
import zipfile

BASE = "https://github.com/tii-racing/drone-racing-dataset/releases/download/v3.0.0/"
BLOCK = 4 << 20


class Parts(io.RawIOBase):
    """An archive that is split into several files on a server, as if it were one."""

    def __init__(self, urls):
        self.parts, self.position, self.cache, size = [], 0, {}, 0
        for url in urls:
            head = subprocess.run(["curl", "-sfIL", "-m", "60", url], capture_output=True, text=True, check=True).stdout
            length = int(re.findall(r"(?i)content-length: (\d+)", head)[-1])
            self.parts.append((size, length, url))
            size += length
        self.size = size

    def seekable(self):
        return True

    def readable(self):
        return True

    def tell(self):
        return self.position

    def seek(self, offset, whence=0):
        self.position = {0: 0, 1: self.position, 2: self.size}[whence] + offset
        return self.position

    def block(self, number):
        if number not in self.cache:
            low, high = number * BLOCK, min((number + 1) * BLOCK, self.size)
            data = b""
            for start, length, url in self.parts:
                first, last = max(low, start), min(high, start + length)
                if first < last:
                    part = f"{first - start}-{last - start - 1}"
                    command = ["curl", "-sfL", "-m", "120", "--retry", "3", "-r", part, url]
                    data += subprocess.run(command, capture_output=True, check=True).stdout
            if len(data) != high - low:
                raise OSError("the server sent too little")
            if len(self.cache) > 12:
                self.cache.pop(next(iter(self.cache)))
            self.cache[number] = data
        return self.cache[number]

    def readinto(self, buffer):
        if self.position >= self.size:
            return 0
        number, begin = divmod(self.position, BLOCK)
        data = self.block(number)[begin : begin + len(buffer)]
        buffer[: len(data)] = data
        self.position += len(data)
        return len(data)


def main(folder):
    os.makedirs(folder, exist_ok=True)
    for kind, count in (("autonomous", 3), ("piloted", 7)):
        urls = [f"{BASE}{kind}_zipchunk{i:02d}" for i in range(1, count + 1)]
        with zipfile.ZipFile(io.BufferedReader(Parts(urls), BLOCK)) as archive:
            for entry in archive.infolist():
                name = os.path.basename(entry.filename)
                if re.fullmatch(r"(imu|mocap)_[\w.-]+\.csv", name):
                    print(name, flush=True)
                    with open(os.path.join(folder, name), "wb") as file:
                        file.write(archive.read(entry))


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    main(sys.argv[1])
