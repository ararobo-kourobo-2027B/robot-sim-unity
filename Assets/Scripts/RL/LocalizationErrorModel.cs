using System;
using System.Collections.Generic;

namespace RobotSim.RL
{
    /// <summary>
    /// Emulates gn10-pointcloud-localization output for training: from the true pose it produces samples at the
    /// localization rate, each describing the pose at its stamp with bias, slow drift, white noise, motion lag,
    /// outages and rare outliers, and delivers each one a latency after its stamp. The policy sees only these samples.
    /// </summary>
    public sealed class LocalizationErrorModel
    {
        private struct TruthSample
        {
            public double T, X, Y, Yaw;
        }

        private struct Pending
        {
            public double Available;
            public PoseSample Sample;
        }

        private readonly List<TruthSample> _truth = new List<TruthSample>();
        private readonly Queue<Pending> _pending = new Queue<Pending>();
        private System.Random _rng = new System.Random(1);

        // Episode parameters.
        private double _period, _jitter, _latency, _latencyJitter, _lag;
        private double _whiteXy, _whiteYaw, _driftXy, _driftYaw, _driftTime;
        private double _dropoutRate, _dropoutLength, _outlierP, _outlierXy;
        private double _biasX, _biasY, _biasYaw;

        // Running state.
        private double _driftX, _driftY, _driftYawState, _driftClock;
        private double _nextCapture;
        private double _dropoutUntil = double.NegativeInfinity;

        public double LatencyS => _latency;
        public double RateHz => 1.0 / _period;

        public void Randomize(System.Random rng, LocalizationRandomization r, float scale)
        {
            _rng = rng;
            _period = 1.0 / Math.Max(1.0, r.rateHz.Sample(rng, scale));
            _jitter = r.rateJitter.Sample(rng, scale);
            _latency = r.latency.Sample(rng, scale);
            _latencyJitter = r.latencyJitter.Sample(rng, scale);
            _lag = r.motionLag.Sample(rng, scale);
            _whiteXy = r.whiteXy.Sample(rng, scale);
            _whiteYaw = r.whiteYaw.Sample(rng, scale);
            double biasXy = r.biasXy.Sample(rng, scale);
            double biasYaw = r.biasYaw.Sample(rng, scale);
            _biasX = Clip(Gaussian() * biasXy, 2.0 * biasXy);
            _biasY = Clip(Gaussian() * biasXy, 2.0 * biasXy);
            _biasYaw = Clip(Gaussian() * biasYaw, 2.0 * biasYaw);
            _driftXy = r.driftXy.Sample(rng, scale);
            _driftYaw = r.driftYaw.Sample(rng, scale);
            _driftTime = Math.Max(0.05, r.driftTime.Sample(rng, scale));
            _dropoutRate = r.dropoutRate.Sample(rng, scale);
            _dropoutLength = r.dropoutLength.Sample(rng, scale);
            _outlierP = r.outlierProbability.Sample(rng, scale);
            _outlierXy = r.outlierXy.Sample(rng, scale);
        }

        /// <summary>Starts an episode at time <paramref name="now"/> with the robot at rest at the given pose and
        /// returns the sample the controller already holds (one latency old).</summary>
        public PoseSample Reset(double now, double x, double y, double yaw)
        {
            _truth.Clear();
            _pending.Clear();
            _driftX = Gaussian() * _driftXy;
            _driftY = Gaussian() * _driftXy;
            _driftYawState = Gaussian() * _driftYaw;
            _driftClock = now;
            _dropoutUntil = double.NegativeInfinity;
            _truth.Add(new TruthSample { T = now - 1.0, X = x, Y = y, Yaw = yaw });
            _truth.Add(new TruthSample { T = now, X = x, Y = y, Yaw = yaw });
            _nextCapture = now + _rng.NextDouble() * _period;
            return MakeSample(now - _latency);
        }

        /// <summary>Records the true pose at <paramref name="now"/> and delivers every sample whose latency elapsed.</summary>
        public void Step(double now, double x, double y, double yaw, Action<PoseSample> deliver)
        {
            if (_truth.Count > 0 && now <= _truth[_truth.Count - 1].T) return;
            // Keep the heading continuous for interpolation.
            if (_truth.Count > 0) yaw = _truth[_truth.Count - 1].Yaw + NavObservationBuilder.WrapAngle(yaw - _truth[_truth.Count - 1].Yaw);
            _truth.Add(new TruthSample { T = now, X = x, Y = y, Yaw = yaw });
            double keep = now - (_lag + _latency + _latencyJitter + 0.5);
            int drop = 0;
            while (drop < _truth.Count - 2 && _truth[drop + 1].T < keep) drop++;
            if (drop > 0) _truth.RemoveRange(0, drop);

            while (_nextCapture <= now)
            {
                double stamp = _nextCapture;
                _nextCapture += _period * (1.0 + _jitter * (2.0 * _rng.NextDouble() - 1.0));
                if (_dropoutRate > 0.0 && stamp >= _dropoutUntil && _rng.NextDouble() < _dropoutRate * _period)
                    _dropoutUntil = stamp + _dropoutLength * (0.5 + _rng.NextDouble());
                if (stamp < _dropoutUntil) continue;
                // In-order transport: a sample never overtakes the one before it.
                _pending.Enqueue(new Pending { Available = stamp + _latency + _latencyJitter * _rng.NextDouble(), Sample = MakeSample(stamp) });
            }

            while (_pending.Count > 0 && _pending.Peek().Available <= now)
                deliver(_pending.Dequeue().Sample);
        }

        private PoseSample MakeSample(double stamp)
        {
            AdvanceDrift(stamp);
            Interpolate(stamp - _lag, out double x, out double y, out double yaw);
            x += _biasX + _driftX + Gaussian() * _whiteXy;
            y += _biasY + _driftY + Gaussian() * _whiteXy;
            yaw += _biasYaw + _driftYawState + Gaussian() * _whiteYaw;
            if (_outlierP > 0.0 && _rng.NextDouble() < _outlierP)
            {
                x += Gaussian() * _outlierXy;
                y += Gaussian() * _outlierXy;
                yaw += Gaussian() * 0.5 * _outlierXy;
            }
            return new PoseSample(stamp, x, y, NavObservationBuilder.WrapAngle(yaw));
        }

        private void AdvanceDrift(double t)
        {
            double dt = t - _driftClock;
            if (dt <= 0.0) return;
            _driftClock = t;
            double a = Math.Exp(-dt / _driftTime);
            double b = Math.Sqrt(Math.Max(0.0, 1.0 - a * a));
            _driftX = a * _driftX + b * _driftXy * Gaussian();
            _driftY = a * _driftY + b * _driftXy * Gaussian();
            _driftYawState = a * _driftYawState + b * _driftYaw * Gaussian();
        }

        private void Interpolate(double t, out double x, out double y, out double yaw)
        {
            int n = _truth.Count;
            if (t <= _truth[0].T)
            {
                x = _truth[0].X; y = _truth[0].Y; yaw = _truth[0].Yaw;
                return;
            }
            for (int i = n - 1; i > 0; i--)
            {
                TruthSample b = _truth[i];
                TruthSample a = _truth[i - 1];
                if (t < a.T) continue;
                double u = b.T > a.T ? Math.Min(1.0, (t - a.T) / (b.T - a.T)) : 1.0;
                x = a.X + (b.X - a.X) * u;
                y = a.Y + (b.Y - a.Y) * u;
                yaw = a.Yaw + (b.Yaw - a.Yaw) * u;
                return;
            }
            TruthSample last = _truth[n - 1];
            x = last.X; y = last.Y; yaw = last.Yaw;
        }

        private double Gaussian()
        {
            double u1 = 1.0 - _rng.NextDouble();
            double u2 = _rng.NextDouble();
            return Math.Sqrt(-2.0 * Math.Log(u1)) * Math.Cos(2.0 * Math.PI * u2);
        }

        private static double Clip(double v, double limit) => Math.Max(-limit, Math.Min(limit, v));
    }
}
