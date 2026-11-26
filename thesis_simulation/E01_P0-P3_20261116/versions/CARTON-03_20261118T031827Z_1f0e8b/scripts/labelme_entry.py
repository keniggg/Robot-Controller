"""Run LabelMe 5.5.0 with its packaged defaults and CARTON-03-only preferences."""
from pathlib import Path

import yaml
from labelme import __version__, config
from labelme.__main__ import main


if __version__ != "5.5.0":
    raise RuntimeError(f"This workspace launcher expects LabelMe 5.5.0, found {__version__}")


def read_packaged_defaults():
    """Use the upstream defaults without copying a config into the user's home."""
    return yaml.safe_load(Path(config.__file__).with_name("default_config.yaml").read_text(encoding="utf-8"))


config.get_default_config = read_packaged_defaults

if __name__ == "__main__":
    main()
