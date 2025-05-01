using System;
using NLoptNet;
using System.Collections.Generic;
using System.Linq;
using System.Runtime.InteropServices;
using System.Text;
using System.Threading.Tasks;

using NLOptBased.Model;

namespace NLOptBased.Solver
{
    internal class ForceBasedOptimizer
    {
        const int N = 50;
        const int NIter = 5000;
        static int Iter = 0;
        const double deltaS = 100.0;   // m
        const double m = 50000.0;      // kg
        const double epsilonV = 1e-3;  // m/s
        const double tolerance = 1e-3;

        const double Vmin = 0.0;
        const double Vmax = 30.0;
        const double Vavg = (Vmin + Vmax) / 2.0;
        const double Vstart = 0.5;
        const double Vend = 0.5;
        const double Pmax = 200.0e3;      // W
        const double Pmin = -2.0 * Pmax;  // W
        const double Pidle = 0.05 * Pmax; // W 
        // Required time - time spent moving at average speed; coefficient 1.2 considers the time it takes to start moving and stop
        const double Tmax = (deltaS * N) / Vavg * 1.2; 
        
        // Cost weights
        const double c1 = 0;      // Penalize if the speed is too low
        const double c2 = 1000;   // Penalize if the speed exceeds limit
        const double c3 = 1.0e-3; // Penaltize if the power is too large
        const double c4 = 40.0;   // Penalize if the time exceeds Tmax
        const double c5 = 0.01;    // Penalize if the force changes quickly.

        public static string[]? Run()
        {
            uint dim = 2 * (N + 1); // [v0..vN, F0..FN]
            NLoptSolver opt = new NLoptSolver(NLoptAlgorithm.LN_COBYLA, dim, tolerance, NIter);

            // Bounds
            double[] lowerBounds = Enumerable.Repeat(Vmin, N + 1).Concat(Enumerable.Repeat(Pmin, N + 1)).ToArray();
            double[] upperBounds = Enumerable.Repeat(Vmax, N + 1).Concat(Enumerable.Repeat(Pmax, N + 1)).ToArray();

            lowerBounds[0] = Vstart;
            upperBounds[0] = Vstart;
            lowerBounds[N] = Vend;
            upperBounds[N] = Vend;

            opt.SetLowerBounds(lowerBounds);
            opt.SetUpperBounds(upperBounds);

            opt.SetMinObjective(ObjectiveFunction);

            // Dynamics constraints
            for (int k = 0; k < N; ++k)
            {
                int idx = k;
                opt.AddEqualZeroConstraint(x => VelocityResidual(x, idx), tolerance);
            }

            opt.SetRelativeToleranceOnOptimizationParameter(tolerance); // Relative tolerance for x
            opt.SetRelativeToleranceOnFunctionValue(tolerance); // Relative tolerance for objective function value

            // Initial guess: v = 0 m/s except first and last, F = 0
            double v0 = 12;// Vavg;
            double fAverage = Pmax / v0;
            double[] x0 = Enumerable.Repeat(v0, N + 1).ToArray();
            x0[0] = Vstart;
            x0[1] = Vstart * 5;
            x0[2] = Vstart * 10;
            x0[3] = Vstart * 20;
            x0[N - 3] = Vend * 20;
            x0[N - 2] = Vend * 10;
            x0[N - 1] = Vend * 5;
            x0[N] = Vend;
            x0 = x0.Concat(Enumerable.Repeat(fAverage, N + 1)).ToArray();

            Iter = 0;
            double? minf = -1.0; // Objective function value
            var result = opt.Optimize(x0, out minf);

            // Generate result lines
            return Results(x0, minf ?? -1.0, result);
        }

        static double VelocityResidual(double[] x, int k)
        {
            double[] v = x.Take(N + 1).ToArray();
            double[] F = x.Skip(N + 1).Take(N + 1).ToArray();

            double vk = v[k];
            double vk1 = v[k + 1];
            double Fk = F[k];
            double Fk1 = F[k + 1];

            double Rk = ResistanceForce.SpeedDependentResistant(vk);
            double Rk1 = ResistanceForce.SpeedDependentResistant(vk1);

            double aAverage = (Fk - Rk + Fk1 - Rk1) / 2.0 / m;
            double expected_vk1 = Math.Sqrt(Math.Max(vk * vk + 2.0 * deltaS * aAverage, 0)); // To prevent negative values
            double residual = vk1 - expected_vk1;
            
            //System.Diagnostics.Debug.WriteLine($"Residual[{k}] = {residual:F6}, vk={vk:F2}, vk+1={vk1:F2}, Fk={Fk:F2}");

            return residual;
        }

        static double ObjectiveFunction(double[] x)
        {
            // Extract speed and force vectors from x
            double[] v = x.Take(N + 1).ToArray();
            double[] F = x.Skip(N + 1).Take(N + 1).ToArray();

            double cost = 0.0;
            double totalTime = 0.0;
            for (int k = 0; k <= N; ++k)
            {
                double vk = v[k];
                double vk1 = k < N ? v[k + 1] : vk;
                double Fk =  F[k];
                double Fk1 = k < N ? F[k + 1] : Fk;
                double P = (Fk + Fk1) * (vk + vk1 + epsilonV);
                if (k > 0)
                {
                    totalTime += (2 * deltaS) / (vk + v[k - 1]);
                }
                cost += c1 / (vk + epsilonV);                   // Penalize if the speed is too low
                cost += c2 * SpeedPenalty(vk, SpeedLimitAt(k)); // Penalize if the speed exceeds limit
                cost += c3 * (P > Pidle ? P : Pidle);           // Penaltize if the power is too large
                cost += c5 * (Fk1 - Fk) * (Fk1 - Fk);           // Penalize if the force changes quickly
            }

            // Penalize if time exceeds Tmax
            cost += c4 * (totalTime - Tmax);

            if (Iter % 100 == 0)
                System.Diagnostics.Debug.WriteLine($"Iteration {Iter}: Objective = {cost:F2}");

            Iter++;
            return cost;
        }
        
        static double SpeedPenalty(double v, double vmax)
        {
            double diff = v - vmax;
            return diff > 0 ? diff * diff : 0;
        }
        
        static double SpeedLimitAt(int k)
        {
            // Example: could vary based on segment
            return Vmax; // constant for now
        }

        static string[]? Results(double[] x, double minf, NloptResult result)
        {
            // Extract speed and power vectors from x
            double[] v = x.Take(N + 1).ToArray();
            double[] F = x.Skip(N + 1).Take(N + 1).ToArray();

            StringBuilder sb = new StringBuilder();
            
            string[] output = new string[N + 5];
            double cumulativeTime = 0.0;
            double cumulativeFuel = 0.0;

            output[0] = $"{"Distance [m]",12}  {"Time [s]",12}  {"Speed [m/s]",10}  {"Force [N]",12}  {"Resistance [N]",12}  {"Power [W]",12}  {"Fuel [t]",12}";

            double Pav = 0;
            for (int k = 0; k <= N; ++k)
            {
                double vk = v[k];
                double Fk = F[k];
                double vk1 = k < N ? v[k + 1] : vk; // Next speed
                double Fk1 = k < N ? F[k + 1] : Fk; // Next power

                double Rk = (ResistanceForce.SpeedDependentResistant((vk + vk1) / 2.0) + (ResistanceForce.SpeedDependentResistant(vk) + ResistanceForce.SpeedDependentResistant(vk1)) / 2.0) / 2.0;

                // Power calculation
                double Pk = Fk * vk;
                double Pk1 = Fk1 * vk1;

                if (k > 0)
                {
                    // fuel consumption proportional to power * time
                    double dt = (2 * deltaS) / (vk + v[k - 1]);
                    cumulativeTime += dt;
                    double Pf = Pk > Pidle ? Pk : Pidle;
                    double Pf1 = Pk1 >= Pidle ? Pk1 : Pidle;
                    Pav = (Pf + Pf1) / 2.0;
                    cumulativeFuel += Pav * dt;
                }

                // Distance calculation
                double distance = k * deltaS;
                output[k + 1] = $"{distance,12:F0}  {cumulativeTime,14:F0}  {vk,16:F1}  {Fk,18:F0}  {Rk,12:F0}  {Pav,18:F0}  {(cumulativeFuel / 1000),12:F0}";
            }

            output[N + 2] = $"Objective function: {minf:F3}\tOptimization result: {result.ToString()}";

            int Nspeed = 20; // Number of a dropped speed to exclude staring and stopping stages
            var speed = v.Skip(Nspeed / 2).Take(N + 1 - Nspeed);
            double averageSpeed = speed.Average();
            double sumOfSquaresOfDifferences = speed.Select(val => (val - averageSpeed) * (val - averageSpeed)).Sum();
            double variance = sumOfSquaresOfDifferences / (speed.Count() - Nspeed);
            double stdDeviation = Math.Sqrt(variance);
            double minSpeed = speed.Min();
            double maxSpeed = speed.Max();

            output[N + 3] = $"Requered time: {Tmax:F0}\tReal time: {cumulativeTime:F0}";
            output[N + 4] = $"Average speed: {averageSpeed:F2}\tStandatd deviation: {stdDeviation:F2}\tMin speed: {minSpeed:F2}\tMax speed: {maxSpeed:F2}";

            return output;
        }
    }

}
