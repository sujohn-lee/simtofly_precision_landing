from dataclasses import dataclass
from collections import deque


def get_stamp_ns(msg):
    return int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)


@dataclass(frozen=True)
class ImageEntry:
    msg: object
    arrival_monotonic_ns: int
    sequence: int


@dataclass(frozen=True)
class PairResult:
    image: object
    camera_info: object
    delta_sec: float
    sequence: int


class SensorSynchronizer:
    """Bounded, one-to-one nearest timestamp pairing.

    CameraInfo samples are consumed once. An image waits while a future
    CameraInfo could still arrive; obsolete CameraInfo is pruned.
    """
    def __init__(self, max_delta_sec=0.05, image_queue_size=10, camera_info_queue_size=20):
        if max_delta_sec < 0:
            raise ValueError("max_delta_sec cannot be negative")
        if image_queue_size < 1 or camera_info_queue_size < 1:
            raise ValueError("queue sizes must be positive")
        self.max_delta_ns = int(max_delta_sec * 1e9)
        self.image_queue_size = int(image_queue_size)
        self.camera_info_queue_size = int(camera_info_queue_size)
        self.images = deque()
        self.camera_infos = deque()
        self._sequence = 0
        self.last_added_sequence = 0
        self.dropped_images = 0
        self.dropped_camera_infos = 0

    def add_image(self, msg, arrival_monotonic_ns):
        self._sequence += 1
        self.last_added_sequence = self._sequence
        entry = ImageEntry(msg, int(arrival_monotonic_ns), self._sequence)
        dropped = None
        if len(self.images) >= self.image_queue_size:
            dropped = self.images.popleft()
            self.dropped_images += 1
        self.images.append(entry)
        return dropped

    def add_camera_info(self, msg):
        dropped = None
        if len(self.camera_infos) >= self.camera_info_queue_size:
            dropped = self.camera_infos.popleft()
            self.dropped_camera_infos += 1
        self.camera_infos.append(msg)
        return dropped

    def pop_pair(self):
        if not self.images or not self.camera_infos:
            return None
        entry = self.images[0]
        image_ns = get_stamp_ns(entry.msg)
        # CameraInfo older than the image tolerance can never match this image.
        while self.camera_infos and get_stamp_ns(self.camera_infos[0]) < image_ns - self.max_delta_ns:
            self.camera_infos.popleft()
        if not self.camera_infos:
            return None

        candidates = [(abs(get_stamp_ns(info) - image_ns), i, info)
                      for i, info in enumerate(self.camera_infos)]
        delta_ns, index, best = min(candidates, key=lambda item: item[0])
        if delta_ns > self.max_delta_ns:
            # If every info is newer than the image, wait for a closer one.
            # If all are already newer beyond tolerance, the image cannot match.
            if get_stamp_ns(self.camera_infos[0]) > image_ns + self.max_delta_ns:
                return None
            return None

        self.images.popleft()
        del self.camera_infos[index]
        return PairResult(entry.msg, best, delta_ns / 1e9, entry.sequence)

    def oldest_image(self):
        return self.images[0] if self.images else None

    def drop_oldest_image(self):
        if not self.images:
            return None
        self.dropped_images += 1
        return self.images.popleft()

    def clear(self):
        self.images.clear()
        self.camera_infos.clear()
