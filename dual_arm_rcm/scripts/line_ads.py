"""Write only the PLC line setpoint; no power, mode or flexible-axis writes."""

import math
import logging
import time
import json
from pathlib import Path
from functools import partial
import threading


class LineAds:
    SYMBOL = "MAIN.JointDataArray[0]"

    def __init__(self, config, connection_factory=None):
        self.config = config
        self.connection_factory = connection_factory
        self.connection = None
        self.model_origin = None
        self.handle = None
        self.last_write = None
        self.write_sequence = 0

    def start(self, model_line_m):
        import pyads

        origin = float(model_line_m)
        units = float(self.config["position_units_per_m"])
        self.output_multiplier = float(self.config.get("output_multiplier", 1.0))
        if not math.isfinite(self.output_multiplier) or self.output_multiplier <= 0:
            raise ValueError("ADS output_multiplier must be finite and positive")
        if not math.isfinite(origin) or not math.isfinite(units) or units == 0:
            raise ValueError("Invalid ADS line origin or position_units_per_m")
        factory = self.connection_factory or pyads.Connection
        self.connection = factory(self.config["ams_net_id"],
                                  int(self.config.get("port", 851)),
                                  self.config["ip"])
        try:
            self.connection.open()
            self.connection.set_timeout(int(self.config.get("startup_timeout_ms", 1000)))
            # PLC applies K_line after reading JointDataArray[0]. Read its live
            # value rather than assuming the archived PLC's value of 50.
            gain = float(self.connection.read_by_name("MAIN.K_line", pyads.PLCTYPE_LREAL))
            actual = float(self.connection.read_by_name("MAIN.line.NcToPlc.ActPos", pyads.PLCTYPE_LREAL))
            if not math.isfinite(gain) or gain == 0 or not math.isfinite(actual):
                raise ValueError("Invalid PLC line gain or actual position")
            self.scale = units / gain
            self.gain = gain
            self.units_per_m = units
            self.plc_origin = actual / gain
            # Match src's AdsVariable: resolve once, write by handle in the loop.
            self.handle = self.connection.get_handle(self.SYMBOL)
            if self.handle is None:
                raise RuntimeError("ADS did not return a line symbol handle")
            self.connection.set_timeout(int(self.config.get("timeout_ms", 20)))
            self.model_origin = origin
        except Exception:
            self.close()
            raise

    def rebase(self, model_line_m):
        """Start a new clutch displacement at the last acknowledged PLC target."""
        origin = float(model_line_m)
        if self.model_origin is None or not math.isfinite(origin) or not 0 <= origin <= .15:
            raise ValueError("Invalid ADS clutch origin")
        if self.last_write is not None:
            self.plc_origin = self.last_write["raw_value"] / self.output_multiplier
        self.model_origin = origin

    def publish(self, model_line_m):
        import pyads

        value = float(model_line_m)
        if self.model_origin is None or not math.isfinite(value) or not 0 <= value <= .15:
            raise ValueError("ADS line target is uninitialized or outside 0..0.15 m")
        target = (self.plc_origin + (value - self.model_origin) * self.scale) * self.output_multiplier
        if not math.isfinite(target):
            raise ValueError("ADS multiplied line target is not finite")
        # A single LREAL write is intentional: never send a six-element array.
        self.connection.write_by_name(self.SYMBOL, target, pyads.PLCTYPE_LREAL,
                                      handle=self.handle)
        # Record only acknowledged writes. This is a command, not axis feedback.
        self.write_sequence += 1
        self.last_write = dict(sequence=self.write_sequence, raw_value=target,
                               plc_target_mm=target * self.gain / abs(self.units_per_m) * 1000,
                               model_line_mm=value * 1000, k_line=self.gain,
                               sent_monotonic_s=time.monotonic())

    def close(self):
        connection, self.connection = self.connection, None
        handle, self.handle = self.handle, None
        self.model_origin = None
        if connection is not None:
            try:
                if handle is not None:
                    connection.release_handle(handle)
            except Exception:
                # Preserve the original communication fault during cleanup.
                logging.getLogger(__name__).warning("ADS line handle release failed", exc_info=True)
            finally:
                connection.close()


def create_line_ads(config):
    settings = config.get("line_ads", {})
    return AsyncLineAds(settings) if settings.get("enabled", False) else None


class AsyncLineAds:
    """Single ADS writer with a latest-only mailbox and bounded outstanding work.

    No IO is done while holding the mailbox lock. Shutdown discards queued work;
    an already executing SDK call cannot be cancelled or physically undone.
    """

    def __init__(self, config, sender=None, clock=time.monotonic):
        self.sender = sender if sender is not None else LineAds(config)
        self.clock = clock
        self.max_age_s = float(config.get("max_command_age_s", .05))
        if not math.isfinite(self.max_age_s) or not 0 < self.max_age_s <= .08:
            raise ValueError("ADS max_command_age_s must be in (0, 0.08]")
        self.condition = threading.Condition()
        self.pending = None
        self.stopping = False
        self.error = None
        self.thread = None
        self.outstanding_since = None
        self.ack_stamp = None
        self.last_write = None
        self.sequence = 0
        self.overwritten = 0
        self.inflight = None
        self.clutch_generation = 0
        self.clutch_origin = None

    def begin_clutch(self, model_line_m):
        origin = float(model_line_m)
        if not math.isfinite(origin) or not 0 <= origin <= .15:
            raise ValueError("Invalid ADS clutch origin")
        with self.condition:
            self._check_locked(self.clock())
            self.clutch_generation += 1
            self.clutch_origin = origin

    def release_clutch(self):
        with self.condition:
            self.pending = None
            # A write already handed to the SDK remains guarded until it returns.
            if self.inflight is None:
                self.outstanding_since = None
            self.condition.notify_all()

    def start(self, model_line_m):
        if self.thread is not None:
            raise RuntimeError("ADS worker already started")
        # Startup reads happen before AUBO enable. Thereafter only the writer
        # owns the connection, including cleanup.
        self.sender.start(model_line_m)
        self.thread = threading.Thread(target=self._run, name="line-ads-writer", daemon=True)
        self.thread.start()

    def _check_locked(self, now):
        if self.error is not None:
            raise RuntimeError(f"line ADS worker failed: {self.error}") from self.error
        if self.stopping:
            raise RuntimeError("line ADS worker stopped")
        # A successfully delivered fixed position does not expire merely because
        # the producer has not submitted another command. The AUBO watchdog owns
        # producer liveness; this guard owns unacknowledged ADS work.
        reference = self.outstanding_since
        if reference is not None and now - reference > self.max_age_s:
            raise RuntimeError(
                f"line ADS unacknowledged command stale: {(now-reference)*1000:.1f} ms "
                f"(limit {self.max_age_s*1000:g} ms)")

    def check_health(self):
        with self.condition:
            self._check_locked(self.clock())

    def publish(self, model_line_m):
        value = float(model_line_m)
        if not math.isfinite(value) or not 0 <= value <= .15:
            raise ValueError("ADS line target is outside 0..0.15 m")
        with self.condition:
            now = self.clock()
            self._check_locked(now)
            if self.thread is None:
                raise RuntimeError("ADS worker not started")
            if self.outstanding_since is None:
                self.outstanding_since = now
            self.sequence += 1
            if self.pending is not None:
                self.overwritten += 1
            self.pending = (self.sequence, value, now,
                            self.clutch_generation, self.clutch_origin)
            self.condition.notify()
        return self.sequence

    def diagnostics(self):
        with self.condition:
            now = self.clock()
            return dict(submitted_sequence=self.sequence, overwritten=self.overwritten,
                        pending_sequence=self.pending[0] if self.pending else None,
                        inflight_sequence=self.inflight,
                        acknowledged_command_age_ms=(
                            1000 * (now-self.ack_stamp) if self.ack_stamp is not None else None),
                        outstanding_age_ms=(
                            1000*(now-self.outstanding_since)
                            if self.outstanding_since is not None else None),
                        max_command_age_ms=1000*self.max_age_s,
                        last_write=self.last_write,
                        error=str(self.error) if self.error is not None else None)

    def _run(self):
        applied_clutch = 0
        try:
            while True:
                with self.condition:
                    while self.pending is None and not self.stopping:
                        self._check_locked(self.clock())
                        self.condition.wait(.01)
                    if self.stopping:
                        return
                    self._check_locked(self.clock())
                    sequence, value, stamp, clutch, origin = self.pending
                    self.pending = None
                    self.inflight = sequence
                begin = self.clock()
                if begin-stamp > self.max_age_s:
                    raise RuntimeError("line ADS queued command expired before write")
                if clutch != applied_clutch:
                    # Writer owns rebasing, so any previous in-flight success is
                    # included before anchoring the next engagement.
                    self.sender.rebase(origin)
                    applied_clutch = clutch
                self.sender.publish(value)
                end = self.clock()
                record = dict(self.sender.last_write, command_sequence=sequence,
                              command_stamp_s=stamp, write_started_s=begin,
                              ads_write_ms=1000*(end-begin),
                              queue_wait_ms=1000*(begin-stamp),
                              command_age_ms=1000*(end-stamp))
                with self.condition:
                    self.last_write = record
                    self.ack_stamp = stamp  # Age of the command, not just the reply.
                    self.inflight = None
                    if end-stamp > self.max_age_s:
                        raise RuntimeError("line ADS write completed with expired command")
                    # Newest pending work remains guarded from its submission;
                    # do not renew an unresolved age on every producer update.
                    self.outstanding_since = self.pending[2] if self.pending else None
        except Exception as error:
            with self.condition:
                self.error = error
                self.pending = None
        finally:
            try:
                self.sender.close()
            except Exception as error:
                with self.condition:
                    self.error = self.error or error

    def stop(self):
        with self.condition:
            self.stopping = True
            self.pending = None
            self.condition.notify_all()

    def close(self):
        self.stop()
        if self.thread is not None:
            self.thread.join(1.0)
            if self.thread.is_alive():
                raise RuntimeError("ADS writer exit unconfirmed; an in-flight write may remain")


def create_line_zero_callback(config_path, hardware_motion_enabled, preflight_only):
    """Read the selected runtime JSON, not the placement geometry dictionary."""
    if not hardware_motion_enabled or preflight_only:
        return None
    settings = json.loads(Path(config_path).read_text(encoding="utf-8")).get("line_ads", {})
    return partial(clear_line_command, settings) if settings.get("enabled", False) else None


def clear_line_command(settings, connection_factory=None):
    """One-shot pre-start command clear; never enable or zero an axis."""
    import pyads

    if not settings.get("enabled", False):
        raise RuntimeError("当前配置未启用 line ADS")
    factory = connection_factory or pyads.Connection
    connection = factory(settings["ams_net_id"], int(settings.get("port", 851)),
                         settings["ip"])
    try:
        connection.open()
        connection.set_timeout(int(settings.get("startup_timeout_ms", 1000)))
        for symbol in ("MAIN.MasterRequest", "MAIN.bMasterFeedActive",
                       "MAIN.bExtModeActive"):
            if connection.read_by_name(symbol, pyads.PLCTYPE_BOOL):
                raise RuntimeError(f"PLC 跟随尚未停止（{symbol}），拒绝清零")
        connection.write_by_name(LineAds.SYMBOL, 0.0, pyads.PLCTYPE_LREAL)
        value = float(connection.read_by_name(LineAds.SYMBOL, pyads.PLCTYPE_LREAL))
        if not math.isfinite(value) or abs(value) > 1e-12:
            raise RuntimeError("line 清零读回不为 0，请检查是否有其他发送程序")
    finally:
        # A close failure must not mask the write/readback error.
        try:
            connection.close()
        except Exception:
            logging.getLogger(__name__).warning("ADS clear connection close failed", exc_info=True)
