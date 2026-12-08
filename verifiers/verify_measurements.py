"""Пересчёт кросс-аудита и критериев из распакованного комплекта без сервера."""

import argparse
import json
from pathlib import Path
import sys
import zipfile


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path)
    options = parser.parse_args()
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import cross_engine_evaluator

    with zipfile.ZipFile(options.archive) as archive:
        result = {"cross_engine": cross_engine_evaluator.verify(archive)}
        if "ASSESSMENT_INPUTS.json" in archive.namelist():
            import verify_criteria

            result["criteria"] = verify_criteria.verify_archive(options.archive)
    print(json.dumps(result, ensure_ascii=False, allow_nan=False))


if __name__ == "__main__":
    main()
