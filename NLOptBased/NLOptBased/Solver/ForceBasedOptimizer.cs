using System;
using NLoptNet;
using System.Collections.Generic;
using System.Linq;
using System.Runtime.InteropServices;
using System.Text;
using System.Threading.Tasks;

using NLOptBased.Model;
using System.Diagnostics;
using NLOptBased.Result;
using NLOptBased.Solver;

namespace NLOptBased.Solver
{
    internal class SourceData
    {
        public const int N = 50;
        public const int IterMax = 5000;
        public static int Iter = 0;
        public const int IterStep = 200;
        public static string[,] iteration = new string[IterMax / IterStep, 3];

        public const double deltaS = 100.0;    // m
        public const double m = 50;            // t
        public const double tolerance = 1e-3;

        public const double Vmin = 0.5;
        public const double Vmax = 24.5;
        public const double Vavg = (Vmin + Vmax) / 2.0;
        public const double Vstart = Vmin;
        public const double Vend = Vmin;
        public const double Vinitial = Vavg;// * 0.5;
        public const double Pmax = 400;            // kW
        public const double Pmin = -2.0 * Pmax;    // kW
        public const double Pidle = 0.05 * Pmax;   // kW 
        public const double Pavg = Pmax / 2;       // kW
        public const double Fthreshold = 1.5;      // kN
    }

    internal class ForceBasedOptimizer
    {
        // Required time - time spent moving at average speed; coefficient 1.2 considers the time it takes to start moving and stop
        const double Tmax = 800;// (SourceData.deltaS * SourceData.N) / SourceData.Vavg * 1.5;
        const double dTmax = 0.02 * Tmax;

        // Cost weights
        const double c1 = 1.0;  // Penaltize if the energy is too large
        const double c2 = 10.0;  // Penaltize if the time deviation is too large
        const double c3 = 0.0;  // Penaltize if the force changes quickly
        const double c4 = 0.0;  // Penaltize a braking force

        public static string[]? Run()
        {
            NLoptSolver? opt = null;
            try
            {
                uint dim = 2 * (SourceData.N + 1); // [v0..vN, F0..FN]
                int forceIdx = SourceData.N + 1; // Index of the first force value in x

                // Create optimizer object
                opt = new NLoptSolver(NLoptAlgorithm.LN_COBYLA, dim, SourceData.tolerance, SourceData.IterMax);

                #region Set bounds
                /*double[] lowerBounds = Enumerable.Repeat(Vmin, N + 1).Concat(Enumerable.Repeat(Pmin, N + 1)).ToArray();
                double[] upperBounds = Enumerable.Repeat(Vmax, N + 1).Concat(Enumerable.Repeat(Pmax, N + 1)).ToArray();

                lowerBounds[0] = Vstart;
                upperBounds[0] = Vstart;
                lowerBounds[N] = Vend;
                upperBounds[N] = Vend;

                opt.SetLowerBounds(lowerBounds);
                opt.SetUpperBounds(upperBounds);*/
                #endregion

                #region Set objective function and constraints
                opt.SetMinObjective(ObjectiveFunction);

                // Dynamics constraints
                for (int k = 0; k < SourceData.N; ++k)
                {
                    int idx = k;
                    // Dynamics train model based on Newton's second law (v[i+1] = v[i] + a[i] * dt)
                    opt.AddEqualZeroConstraint(x => DynamicModel.VelocityResidual(x, idx), SourceData.tolerance);

                    // Speed constraint (Vmin <= v[i] <= Vmax)
                    opt.AddLessOrEqualZeroConstraint(x => VminLessSpeedAt(x[idx]), SourceData.tolerance);
                    opt.AddLessOrEqualZeroConstraint(x => SpeedLessVmaxAt(x[idx], idx), SourceData.tolerance);

                    // Power constraint (Pmin <= F[i] * v[i] <= Pmax)
                    opt.AddLessOrEqualZeroConstraint(x => PowerLimitAt(x[forceIdx + idx], x[idx]), SourceData.tolerance);

                    if (k < SourceData.N - 1)
                        // Force changing constraint (Abs(F[i+1] - F[i]) < Ftolerance)
                        opt.AddLessOrEqualZeroConstraint(x => ForceChangingAt(x[forceIdx + idx + 1], x[forceIdx + idx], idx), SourceData.tolerance);
                }
                #endregion

                opt.SetRelativeToleranceOnOptimizationParameter(SourceData.tolerance); // Relative tolerance for x
                opt.SetRelativeToleranceOnFunctionValue(SourceData.tolerance);         // Relative tolerance for objective function value

                #region Initial optimization parameters
                double[] parameters = Enumerable.Repeat(SourceData.Vinitial, SourceData.N + 1).ToArray();
                // Set initial speed and force values
                /*parameters[0] = SourceData.Vstart;
                parameters[1] = SourceData.Vstart + 2;
                parameters[2] = SourceData.Vstart + 3;
                parameters[3] = SourceData.Vstart + 4;*/
                /*parameters[SourceData.N - 3] = SourceData.Vend + 4;
                parameters[SourceData.N - 2] = SourceData.Vend + 3;
                parameters[SourceData.N - 1] = SourceData.Vend + 2;*/
                parameters[SourceData.N] = SourceData.Vend;
                // TODO: The initial force values should be set as small as possible
                double fInitial = SourceData.Pidle / SourceData.Vmax;
                parameters = parameters.Concat(Enumerable.Repeat(fInitial, SourceData.N + 1)).ToArray();
                #endregion

                #region Run optimization
                SourceData.Iter = 0;
                double? objectiveMin = -1.0; // Minimum value of the objective function
                NloptResult result = opt.Optimize(parameters, out objectiveMin);

                if (result < NloptResult.SUCCESS)
                {
                    Debug.WriteLine($"Optimization failed: {result.ToString()}");
                    return null;
                }
                #endregion

                // Generate results
                return Results.Get(parameters, objectiveMin ?? -1.0, result, Tmax, SourceData.deltaS, forceIdx, SourceData.iteration);
            }
            catch (Exception ex)
            {
                Debug.WriteLine($"Error: {ex.Message}");
                return null;
            }
            finally
            {
                opt?.Dispose();
            }
        }

        static double ObjectiveFunction(double[] parameters)
        {
            // Extract speed and force vectors from x
            double[] speed = parameters.Take(SourceData.N + 1).ToArray();
            double[] force = parameters.Skip(SourceData.N + 1).Take(SourceData.N + 1).ToArray();

            double cost = 0.0;
            double totalTime = 0.0;
            double totalPower = 0.0;
            double totalEnergy = 0.0;
            for (int k = 0; k <= SourceData.N; ++k)
            {
                double vk = k < SourceData.N ? speed[k] : speed[k - 1];
                double vk1 = k < SourceData.N ? speed[k + 1] : speed[k];
                double Fk = force[k];
                double Fk1 = k < SourceData.N ? force[k + 1] : Fk;
                
                // Average power for this segment
                double P = PowerAt(Fk, vk, Fk1, vk1);
                totalPower += P;

                double dt = TimeAt(vk, vk1);
                totalTime += k == 0 ? 0 : dt;

                // Total fuel consumption
                totalEnergy += EnergyAt(P, dt);

                // Penalize if the force changes quickly
                cost += c3 * (((Fk1 - Fk) * SourceData.deltaS / SourceData.N) * ((Fk1 - Fk) * SourceData.deltaS / SourceData.N));

                // Penaltize braking mode
                if (Fk < 0 && Fk1 < 0)
                    cost += -c4 * ((Fk + Fk1) / 2.0 * SourceData.deltaS / SourceData.N);
            }

            // Penalize if the total power is too large
            cost += c1 * totalEnergy / 1.0e3;

            // Penalize if time exceeds Tmax
            double deltaT = totalTime - Tmax;
            if (Math.Abs(deltaT - dTmax) > 0)
            {
                double deltaE = EnergyAt(/*SourceData.Pavg*/totalPower/SourceData.N, deltaT);
                cost += c2 * ((deltaE / 1.0e3) * (deltaE / 1.0e3));
            }

            if (SourceData.Iter % SourceData.IterStep == 0)
            {
                int itterRow = SourceData.Iter / SourceData.IterStep;
                SourceData.iteration[itterRow, 0] = $"{cost:F2}";
                SourceData.iteration[itterRow, 1] = $"{totalTime:F2}";
                SourceData.iteration[itterRow, 2] = $"{(totalEnergy / 1.0e3):F2}";

                Debug.WriteLine($"Iteration {SourceData.Iter}: Objective = {cost:F2} dTime = {deltaT:F2} Energy = {(totalEnergy / 1.0e3):F2}");
            }
            SourceData.Iter++;

            return cost;
        }

        static double SpeedLessVmaxAt(double v, int idx)
        {
            if (idx > 2 && idx < SourceData.N - 2)
                return v - SourceData.Vmax;
            
            if (idx == 0 || idx == SourceData.N)
                return v - SourceData.Vmin;
            if (idx == 1 || idx == SourceData.N - 1)
                return v - (SourceData.Vmin + 2);

            return v - (SourceData.Vmin + 4);
        }
        static double VminLessSpeedAt(double v)
        {
            return SourceData.Vmin - v;
        }
        static double PowerLimitAt(double f, double v)
        {
            // Pmin and Pmax are constants
            return f >= 0
                ? (f * v) - SourceData.Pmax
                : SourceData.Pmin - (f * v);
        }

        static double ForceChangingAt(double fk1, double fk, int distanceIdx)
        {
            if (distanceIdx == 0)
                return fk - 20;

            if ((fk1 > 0 && fk > 0) && fk1 < fk)
                // Decreasing tractive force -> any rate
                return -1.0;

            if ((fk1 < 0 && fk < 0) && fk1 > fk)
                // Decreasing breaking force -> any rate
                return -1.0;

            return (fk1 - fk) - SourceData.Fthreshold;
        }

        public static double PowerAt(double Fk, double vk, double Fk1, double vk1)
        {
            // Power at the beginning and end of the segment
            double Pk = Fk * vk;
            double Pk1 = Fk1 * vk1;

            // Effective power at the beginning and end of the segment
            double Pf = Pk >= SourceData.Pidle ? Pk : SourceData.Pidle;
            double Pf1 = Pk1 >= SourceData.Pidle ? Pk1 : SourceData.Pidle;
            // Average power for this segment
            double Pavg = (Pf + Pf1) / 2.0;

            return Pavg;
        }

        public static double EnergyAt(double P, double dt)
        {
            return P * dt; // Energy consumption for this segment
        }

        public static double TimeAt(double startV, double endV)
        {
            return (2.0 * SourceData.deltaS) / (startV + endV);
        }
    }
}
