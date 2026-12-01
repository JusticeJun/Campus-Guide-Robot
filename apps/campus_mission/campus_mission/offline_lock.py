"""Process-visible interlock for offline semantic discovery."""
from contextlib import contextmanager
import fcntl
from pathlib import Path


def lock_path():
    return Path.home()/'.cache'/'campus-semantic-discovery.lock'


@contextmanager
def _gpu_lock(mode, message):
    path = lock_path()
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('a') as stream:
        try:
            fcntl.flock(stream, mode | fcntl.LOCK_NB)
        except BlockingIOError:
            raise ValueError(message) from None
        yield


def discovery_lock():
    return _gpu_lock(fcntl.LOCK_EX, '다른 작업에서 로컬 GPU를 사용하고 있습니다.')


def inference_lock():
    return _gpu_lock(fcntl.LOCK_SH, '다른 오프라인 작업이 로컬 GPU를 사용 중입니다. 작업이 끝난 뒤 다시 요청해 주세요.')


def offline_gpu_busy():
    path=lock_path()
    try:
        with path.open('r') as stream:
            try:fcntl.flock(stream,fcntl.LOCK_SH|fcntl.LOCK_NB)
            except BlockingIOError:return True
    except FileNotFoundError:
        pass
    return False


def ensure_no_discovery():
    if offline_gpu_busy():
        raise ValueError('다른 오프라인 작업이 로컬 GPU를 사용 중입니다. 작업이 끝난 뒤 다시 요청해 주세요.')
