import os
import sys

# Mirror the module entrypoint, which runs from src/ so `from models...` and
# `from ct_protocol import ...` resolve.
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
