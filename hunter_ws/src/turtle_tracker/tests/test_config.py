"""Tests for the Pydantic config layer and its bridge to the core."""

from dataclasses import fields

import pytest
from pydantic import ValidationError

from tracker_pkg.tracker_pkg.geometry.core import ControlParams
from tracker_pkg.tracker_pkg.geometry.config import Config, ControlConfig


# --- defaults stay in sync with the core value -----------------------------
def test_control_config_defaults_match_control_params():
    cfg = ControlConfig()
    params = ControlParams()
    for f in fields(params):
        assert getattr(cfg, f.name) == getattr(params, f.name), f"drift in {f.name}"


def test_to_params_produces_equal_control_params():
    cfg = ControlConfig(k_linear=2.0, slowdown_radius=0.8)
    params = cfg.to_params()
    assert isinstance(params, ControlParams)
    assert params.k_linear == 2.0
    assert params.slowdown_radius == 0.8


# --- validation actually fires ---------------------------------------------
def test_negative_gain_rejected():
    with pytest.raises(ValidationError):
        ControlConfig(k_linear=-1.0)


def test_zero_cap_rejected():
    with pytest.raises(ValidationError):
        ControlConfig(max_linear=0.0)


@pytest.mark.parametrize("bad_dt", [0.0, -0.1])
def test_nonpositive_dt_rejected(bad_dt):
    with pytest.raises(ValidationError):
        Config(dt=bad_dt)


def test_unordered_bounds_rejected():
    with pytest.raises(ValidationError):
        Config(bounds=(10.0, 1.0))


def test_unordered_arena_rejected():
    with pytest.raises(ValidationError):
        Config(arena=(11.0, 0.0))


def test_bounds_outside_arena_rejected():
    with pytest.raises(ValidationError):
        Config(arena=(0.0, 11.0), bounds=(0.5, 20.0))


def test_negative_min_separation_rejected():
    with pytest.raises(ValidationError):
        Config(min_separation=-1.0)


def test_unknown_key_rejected():
    with pytest.raises(ValidationError):
        Config(typo_gain=1.0)


# --- YAML loading ----------------------------------------------------------
def test_from_yaml_overrides_and_defaults(tmp_path):
    path = tmp_path / "hunt.yaml"
    path.write_text(
        "hunter: chaser\n"
        "collision_radius: 0.75\n"
        "control:\n"
        "  k_angular: 5.0\n"
    )
    cfg = Config.from_yaml(path)
    assert cfg.hunter == "chaser"
    assert cfg.collision_radius == 0.75
    assert cfg.control.k_angular == 5.0       # overridden
    assert cfg.control.k_linear == 1.0        # still default
    assert cfg.bounds == (0.5, 10.5)          # still default


def test_from_yaml_empty_file_is_all_defaults(tmp_path):
    path = tmp_path / "empty.yaml"
    path.write_text("")
    assert Config.from_yaml(path) == Config()


# --- wiring into a World ---------------------------------------------------
def test_build_world_threads_config_through():
    cfg = Config(
        hunter="t1",
        collision_radius=0.9,
        bounds=(1.0, 9.0),
        control=ControlConfig(k_linear=3.0),
    )
    world = cfg.build_world()
    assert world.hunter == "t1"
    assert world.collision_radius == 0.9
    assert world.bounds == (1.0, 9.0)
    assert world.control.k_linear == 3.0      # plain ControlParams now
    assert isinstance(world.control, ControlParams)


def test_build_world_threads_min_separation():
    world = Config(min_separation=1.25).build_world()
    assert world.min_separation == 1.25
