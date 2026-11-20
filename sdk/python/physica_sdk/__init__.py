# Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
"""Python client SDK for the Physica network gateway."""

from physica_sdk.client import CommandRejected, PhysicaClient, PhysicaError
from physica_sdk.protocol import Mode, Status, Telemetry

__all__ = ['PhysicaClient', 'PhysicaError', 'CommandRejected', 'Mode', 'Status', 'Telemetry']
__version__ = '0.1.0'
