class TfAuthorityTracker:
    """Tracks publisher identities and freshness for one canonical TF edge."""

    def __init__(self, parent_frame: str, child_frame: str) -> None:
        if not parent_frame or not child_frame or parent_frame == child_frame:
            raise ValueError("canonical TF frames must be distinct and non-empty")
        self._parent_frame = parent_frame
        self._child_frame = child_frame
        self._authorities: set[bytes] = set()
        self._latest_stamp_ns: int | None = None

    @property
    def authority_count(self) -> int:
        return len(self._authorities)

    def observe(
        self,
        parent_frame: str,
        child_frame: str,
        stamp_ns: int,
        publisher_gid: bytes,
    ) -> None:
        if parent_frame != self._parent_frame or child_frame != self._child_frame:
            return
        if stamp_ns <= 0:
            raise ValueError("canonical TF timestamp must be positive")
        if not publisher_gid:
            raise ValueError("canonical TF publisher GID must be non-empty")
        self._authorities.add(bytes(publisher_gid))
        if self._latest_stamp_ns is None or stamp_ns > self._latest_stamp_ns:
            self._latest_stamp_ns = stamp_ns

    def age_seconds(self, now_ns: int) -> float:
        if self._latest_stamp_ns is None:
            raise AssertionError("canonical TF has not been observed")
        if now_ns < self._latest_stamp_ns:
            raise AssertionError("canonical TF timestamp is in the future")
        return (now_ns - self._latest_stamp_ns) / 1_000_000_000.0

    def assert_healthy(self, now_ns: int, max_age_seconds: float) -> None:
        if self.authority_count != 1:
            raise AssertionError(
                f"canonical TF has {self.authority_count} publishers; expected 1"
            )
        age = self.age_seconds(now_ns)
        if age > max_age_seconds:
            raise AssertionError(
                f"canonical TF is stale: {age:.3f}s > {max_age_seconds:.3f}s"
            )
