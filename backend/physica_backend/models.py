# Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
"""Request models (pydantic v2). Validation here is a convenience; the robot-side safety
layer enforces the real limits regardless of what the API accepts."""

from typing import List

from pydantic import BaseModel, Field


class ModeRequest(BaseModel):
    mode: int = Field(ge=0, le=3, description='0 IDLE, 1 MANUAL, 2 AUTONOMOUS, 3 EXTERNAL')


class VelocityCommand(BaseModel):
    linear: float = Field(ge=-1.0, le=1.0, description='m/s')
    angular: float = Field(ge=-3.0, le=3.0, description='rad/s')


class EstopRequest(BaseModel):
    reason: str = Field(default='dashboard', max_length=200)


class ResetRequest(BaseModel):
    confirmation: str = Field(description='must be exactly "RESET"')


class GoalRequest(BaseModel):
    x: float
    y: float
    tolerance: float = Field(default=0.25, gt=0.0, le=2.0)


class Waypoint(BaseModel):
    x: float
    y: float


class MissionRequest(BaseModel):
    waypoints: List[Waypoint] = Field(min_length=1, max_length=50)
    loop: bool = False


class FollowRequest(BaseModel):
    target: str = Field(default='red', max_length=32, description='colour class, or "" / "stop"')
