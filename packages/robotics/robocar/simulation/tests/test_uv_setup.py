#!/usr/bin/env python3
"""
Test file to verify uv setup and basic imports work correctly.
"""

import asyncio
import sys

import pytest


def test_python_version():
    """Test that we're running Python 3.12+ (pyproject.toml requires-python)"""
    assert sys.version_info >= (3, 12), f"Python 3.12+ required, got {sys.version}"


def test_basic_imports():
    """Test that core Python libraries can be imported"""

    import numpy as np

    assert np.__version__
    print(f"✓ NumPy {np.__version__}")


@pytest.mark.asyncio
async def test_asyncio_functionality():
    """Test that asyncio works correctly"""

    async def test_coroutine():
        await asyncio.sleep(0.001)
        return "success"

    result = await test_coroutine()
    assert result == "success"
    print("✓ Asyncio functionality working")


if __name__ == "__main__":
    pytest.main([__file__, "-v"])
