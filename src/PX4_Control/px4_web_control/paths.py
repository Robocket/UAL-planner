"""Locate the checkout that owns ignored runtime data and source resources."""
import os
from pathlib import Path


def workspace_root():
    configured = os.environ.get("UAL_WORKSPACE_ROOT")
    if configured:
        root = Path(configured).expanduser().resolve()
        if not (root / "src/PX4_Control/package.xml").is_file():
            raise RuntimeError(f"Invalid UAL_WORKSPACE_ROOT: {root}")
        return root
    for root in Path(__file__).resolve().parents:
        if (root / "src/PX4_Control/package.xml").is_file():
            return root
    raise RuntimeError("Set UAL_WORKSPACE_ROOT to the UAL checkout before launching")
