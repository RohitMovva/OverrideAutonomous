"""``python -m log_viewer``. Nothing runs at import: the index scanner's spawned worker
processes re-import this module as ``__mp_main__``."""

import sys

if __name__ == "__main__":
    from log_viewer.app import main

    sys.exit(main())
