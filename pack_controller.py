"""드라이버 PC용 로컬 배포본을 만든다. ROS를 초기화하거나 파일을 전송하지 않는다."""
from datetime import datetime
import hashlib
import logging
from pathlib import Path
import shutil
from tempfile import TemporaryDirectory
from zipfile import ZIP_DEFLATED, ZipFile

ROOT = Path(__file__).resolve().parent
NAME = "input_shaper_controller"


def build():
    sources = [ROOT / name for name in ("run_controller.py", "config/straight.json",
                                         "config/main_real.json", "docs/드라이버_PC.md")]
    sources += sorted((ROOT / "src").rglob("*.py"))
    target = ROOT / "output" / (NAME + ".zip")
    target.parent.mkdir(exist_ok=True)
    with TemporaryDirectory(dir=target.parent) as scratch:
        archive = Path(scratch) / target.name
        with ZipFile(archive, "x", ZIP_DEFLATED) as out:
            for path in sources:
                if path.resolve() != path or not path.is_file():
                    raise ValueError(f"배포 원본을 확인하세요. {path}")
                if "__pycache__" not in path.parts:
                    out.write(path, Path(NAME) / path.relative_to(ROOT))
        with ZipFile(archive) as check:
            if check.testzip() is not None:
                raise ValueError("배포 ZIP 무결성 확인 실패")
            logging.info("files=%d sha256=%s", len(check.namelist()),
                         hashlib.sha256(archive.read_bytes()).hexdigest())
        if target.is_symlink():
            raise ValueError("출력 ZIP이 심볼릭 링크입니다.")
        if target.exists():
            backup = target.with_suffix(datetime.now().strftime(".%Y%m%d_%H%M%S_%f.zip"))
            with target.open("rb") as old, backup.open("xb") as copy:
                shutil.copyfileobj(old, copy)
            logging.info("backup=%s", backup)
        archive.replace(target)
    return target


if __name__ == "__main__":
    log = ROOT / "logs/pack_controller.log"
    log.parent.mkdir(exist_ok=True)
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s",
                        handlers=[logging.FileHandler(log), logging.StreamHandler()])
    logging.info("START pack_controller root=%s ros=False", ROOT)
    try:
        print(build())
    except Exception:
        logging.exception("END pack_controller status=1")
        raise
    logging.info("END pack_controller status=0")
