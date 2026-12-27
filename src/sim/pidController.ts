export interface PidConfig {
  kp: number;
  ki: number;
  kd: number;
  gearRatio: number;
  encoderPpr: number;
  watchdogMs: number;
  maxMotorRpm: number;
}

export const DEFAULT_PID_CONFIG: PidConfig = {
  kp: 1.8,
  ki: 3.2,
  kd: 0.08,
  gearRatio: 30,
  encoderPpr: 11,
  watchdogMs: 500,
  maxMotorRpm: 150,
};

export interface PidSample {
  t: number;
  targetLeftRpm: number;
  actualLeftRpm: number;
  targetRightRpm: number;
  actualRightRpm: number;
  pwmLeft: number;
  pwmRight: number;
}

export class WheelPidState {
  integral = 0;
  prevError = 0;
  actualRadPerSec = 0;
  pwm = 0;
  encoderTicks = 0;
  private tickRemainder = 0;

  reset(): void {
    this.integral = 0;
    this.prevError = 0;
    this.actualRadPerSec = 0;
    this.pwm = 0;
    this.encoderTicks = 0;
    this.tickRemainder = 0;
  }

  step(
    targetRadPerSec: number,
    dt: number,
    cfg: PidConfig,
    motorDisabled: boolean
  ): { actualRadPerSec: number; pwm: number; targetRpm: number; actualRpm: number } {
    const radToRpm = 60 / (Math.PI * 2);
    const maxRadPerSec = (cfg.maxMotorRpm / radToRpm);
    const clampedTarget = motorDisabled
      ? 0
      : Math.max(-maxRadPerSec, Math.min(maxRadPerSec, targetRadPerSec));

    if (motorDisabled && Math.abs(this.actualRadPerSec) < 0.02) {
      this.integral = 0;
      this.prevError = 0;
      this.pwm = 0;
      this.actualRadPerSec = 0;
    } else {
      const error = clampedTarget - this.actualRadPerSec;
      this.integral = Math.max(-8, Math.min(8, this.integral + error * dt));
      const derivative = dt > 1e-5 ? (error - this.prevError) / dt : 0;
      this.prevError = error;

      // Feedforward + PID output mapped to Cytron MDD10A PWM (-255..255)
      const ff = (clampedTarget / maxRadPerSec) * 210;
      const u = ff + (cfg.kp * error + cfg.ki * this.integral + cfg.kd * derivative) * 18;
      this.pwm = motorDisabled ? 0 : Math.max(-255, Math.min(255, Math.round(u)));

      // First-order DC geared motor plant response
      const motorTargetRad = (this.pwm / 255) * maxRadPerSec * 1.15;
      const tau = 0.095;
      const alpha = 1 - Math.exp(-dt / tau);
      this.actualRadPerSec += (motorTargetRad - this.actualRadPerSec) * alpha;

      // Prevent tiny residual creep at zero target
      if (Math.abs(clampedTarget) < 1e-3 && Math.abs(this.actualRadPerSec) < 0.03) {
        this.actualRadPerSec = 0;
      }
    }

    // Encoder pulses per wheel revolution (4x quadrature)
    const ticksPerWheelRev = cfg.encoderPpr * cfg.gearRatio * 4;
    const wheelRevs = (this.actualRadPerSec * dt) / (Math.PI * 2);
    const exactTicks = wheelRevs * ticksPerWheelRev + this.tickRemainder;
    const wholeTicks = Math.trunc(exactTicks);
    this.tickRemainder = exactTicks - wholeTicks;
    this.encoderTicks += wholeTicks;

    return {
      actualRadPerSec: this.actualRadPerSec,
      pwm: this.pwm,
      targetRpm: clampedTarget * radToRpm,
      actualRpm: this.actualRadPerSec * radToRpm,
    };
  }
}

export class Esp32ControllerSim {
  readonly left = new WheelPidState();
  readonly right = new WheelPidState();
  readonly history: PidSample[] = [];
  readonly maxHistory = 160;
  watchdogTripped = false;
  private sampleAccum = 0;

  reset(): void {
    this.left.reset();
    this.right.reset();
    this.history.length = 0;
    this.watchdogTripped = false;
    this.sampleAccum = 0;
  }

  step(
    simTime: number,
    dt: number,
    targetLeftRad: number,
    targetRightRad: number,
    timeSinceLastCmdMs: number,
    cfg: PidConfig
  ): { leftRad: number; rightRad: number } {
    this.watchdogTripped = timeSinceLastCmdMs > cfg.watchdogMs;
    const l = this.left.step(targetLeftRad, dt, cfg, this.watchdogTripped);
    const r = this.right.step(targetRightRad, dt, cfg, this.watchdogTripped);

    this.sampleAccum += dt;
    if (this.sampleAccum >= 0.04) {
      this.sampleAccum = 0;
      this.history.push({
        t: simTime,
        targetLeftRpm: l.targetRpm,
        actualLeftRpm: l.actualRpm,
        targetRightRpm: r.targetRpm,
        actualRightRpm: r.actualRpm,
        pwmLeft: l.pwm,
        pwmRight: r.pwm,
      });
      if (this.history.length > this.maxHistory) {
        this.history.shift();
      }
    }

    return {
      leftRad: l.actualRadPerSec,
      rightRad: r.actualRadPerSec,
    };
  }
}
