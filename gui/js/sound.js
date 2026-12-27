// Main rotor, tail rotor, motor and airflow, synthesised from the model's rotor speed, thrust
// and throttle. No samples.

const SPEED_OF_SOUND = 340;
const TAIL_RATIO = 4.6;              // tail to main rotor speed of a servo-tail heli

export class Sound {
  constructor() {
    this.on = false;
  }

  // Browsers only allow sound after a click or key press, so this is called from one.
  async toggle() {
    if (!this.context) this.build();
    this.on = !this.on;
    if (this.on) await this.context.resume();
    this.master.gain.setTargetAtTime(this.on ? 0.5 : 0, this.context.currentTime, 0.05);
    return this.on;
  }

  build() {
    const ctx = this.context = new AudioContext();
    this.master = new GainNode(ctx, { gain: 0 });
    const limiter = new DynamicsCompressorNode(ctx, { threshold: -12, ratio: 12 });
    this.master.connect(limiter).connect(ctx.destination);
    const voice = (type, filter) => {
      const osc = new OscillatorNode(ctx, { type, frequency: 20 });
      const gain = new GainNode(ctx, { gain: 0 });
      if (filter) osc.connect(filter).connect(gain);
      else osc.connect(gain);
      gain.connect(this.master);
      osc.start();
      return { osc, gain };
    };
    // Blade passing with its harmonics: fuller and sharper the more the blades carry.
    this.mainFilter = new BiquadFilterNode(ctx, { type: "lowpass", frequency: 300 });
    this.main = voice("sawtooth", this.mainFilter);
    this.tail = voice("triangle", null);
    this.motor = voice("triangle", null);

    // Air through the rotor, chopped by the blades: noise with the blade frequency on it.
    const noise = ctx.createBuffer(1, ctx.sampleRate * 2, ctx.sampleRate);
    const data = noise.getChannelData(0);
    for (let i = 0; i < data.length; i++) data[i] = Math.random() * 2 - 1;
    const air = new AudioBufferSourceNode(ctx, { buffer: noise, loop: true });
    this.airFilter = new BiquadFilterNode(ctx, { type: "bandpass", frequency: 700, Q: 0.5 });
    this.airGain = new GainNode(ctx, { gain: 0 });
    this.chop = new OscillatorNode(ctx, { type: "sine", frequency: 20 });
    this.chopDepth = new GainNode(ctx, { gain: 0 });
    this.chop.connect(this.chopDepth).connect(this.airGain.gain);
    air.connect(this.airFilter).connect(this.airGain).connect(this.master);
    air.start();
    this.chop.start();
  }

  // closing: speed towards the listener, m/s.
  update({ rpm, rpmRef, thrust, throttle, airspeed, distance, closing, gear, blades, tailMotor, tail }) {
    if (!this.on) return;
    const at = this.context.currentTime;
    const set = (param, value) => param.setTargetAtTime(value, at, 0.03);
    const doppler = SPEED_OF_SOUND / (SPEED_OF_SOUND - Math.max(-100, Math.min(100, closing)));
    const near = 1 / (1 + distance / 12);
    const speed = Math.min(1.3, rpm / rpmRef);
    const load = Math.min(3, thrust);
    const turnHz = rpm / 60 * doppler;
    const bladeHz = Math.max(1, turnHz * blades);

    set(this.main.osc.frequency, bladeHz);
    set(this.mainFilter.frequency, (150 + 500 * speed + 500 * load) * (0.4 + 0.6 * near));
    set(this.main.gain.gain, speed ** 2 * (0.35 + 0.35 * load) * near);
    const tailHz = tailMotor ? 150 * Math.sqrt(Math.max(0, tail)) * doppler : turnHz * TAIL_RATIO;
    set(this.tail.osc.frequency, Math.max(1, tailHz * 2));
    set(this.tail.gain.gain, 0.16 * Math.min(1, speed) ** 2 * near);
    set(this.motor.osc.frequency, Math.max(1, turnHz * gear * 5));
    set(this.motor.gain.gain, (0.015 + 0.05 * throttle) * Math.min(1, speed * 3) * near * near);
    const wash = (0.10 * speed ** 2 + 0.12 * speed * load + 0.2 * Math.min(1.5, airspeed / 30) ** 2) * near;
    set(this.chop.frequency, bladeHz);
    set(this.airFilter.frequency, 450 + 250 * load + 12 * airspeed);
    set(this.airGain.gain, wash);
    set(this.chopDepth.gain, wash * 0.7);
  }
}
