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
using System.Windows.Controls.Primitives;

namespace NLOptBased.Solver
{
    internal class StopOptimizationException : Exception
    {
        public StopOptimizationException(string message) : base(message) { }
    }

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

        public const double Pmax = 400;                 // kW
        public const double Pmin = -2.0 * Pmax;         // kW
        public const double Pidle = 0.02 * Pmax;        // kW 
        public const double Pavg = (Pmax - Pidle) / 2;  // kW
        public const double Fthreshold = 1.5;           // kN

        // Required time - time spent moving at average speed; coefficient 1.2 considers the time it takes to start moving and stop
        public const double Tmax = 650;
        public const double dTmax = 0.02 * Tmax;

        // Initial state
        public const double Distance = deltaS * N;              // m
        public const double averageSpeed = Distance / Tmax;     // Average speed based on the total distance and required time
        public const double correctedSpeed = 1.5 * averageSpeed;
        public const double Vinitial = correctedSpeed < Vmax    // Initial speed value based on the total distance and required time
            ? correctedSpeed 
            : Vmax;
        public const double Finitial = Pmax / Vavg;             // Initial force value
    }

    internal class ForceBasedOptimizer
    {
        // Cost weights
        const double c1 = 1.0;  // Penaltize if the energy is too large
        const double c2 = 1.0;  // Penaltize if the time deviation is too large
        const double c3 = 0.0;  // Penaltize if the force changes quickly
        const double c4 = 0.0;  // Penaltize a braking force

        static double lambda = 0.5;

        static NLoptSolver? optimizer = null;

        public static string[]? Run()
        {

            try
            {
                uint dim = 2 * (SourceData.N + 1); // [v0..vN, F0..FN]
                int forceIdx = SourceData.N + 1; // Index of the first force value in x

                // Create optimizer object
                optimizer = new NLoptSolver(NLoptAlgorithm.LN_COBYLA, dim, SourceData.tolerance, SourceData.IterMax);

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
                optimizer.SetMinObjective(ObjectiveFunction);

                // Dynamics constraints
                for (int k = 0; k <= SourceData.N; ++k)
                {
                    int idx = k;
                    // Dynamics train model
                    optimizer.AddEqualZeroConstraint(x => DynamicModel.Model(x, idx), SourceData.tolerance);

                    // Speed constraint Vmin <= v[i] <= Vmax
                    optimizer.AddLessOrEqualZeroConstraint(x => VminLessSpeedAt(x[idx]), SourceData.tolerance);
                    optimizer.AddLessOrEqualZeroConstraint(x => SpeedLessVmaxAt(x[idx], idx), SourceData.tolerance);

                    // Power constraint Pmin <= F[i] * v[i] <= Pmax
                    optimizer.AddLessOrEqualZeroConstraint(x => PowerLessPmaxAt(x[forceIdx + idx], x[idx]), SourceData.tolerance);

                    if (idx <= SourceData.N - 1)
                        // Force changing constraint Abs(F[i+1] - F[i]) < Ftolerance
                        optimizer.AddLessOrEqualZeroConstraint(x => ForceChangingAt(x[forceIdx + idx + 1], x[forceIdx + idx], idx), SourceData.tolerance);
                }
                #endregion

                optimizer.SetRelativeToleranceOnOptimizationParameter(SourceData.tolerance); // Relative tolerance for x
                optimizer.SetRelativeToleranceOnFunctionValue(SourceData.tolerance);         // Relative tolerance for objective function value

                #region Initial optimization parameters
                double[] parameters = Enumerable.Repeat(SourceData.Vinitial, SourceData.N + 1).ToArray();
                // Set initial speed and force values
                parameters[0] = SourceData.Vstart;
                parameters[SourceData.N] = SourceData.Vend;
                parameters = parameters.Concat(Enumerable.Repeat(SourceData.Finitial, SourceData.N + 1)).ToArray();
                #endregion

                #region Run optimization
                SourceData.Iter = 0;
                double? objectiveMin = -1.0; // Minimum value of the objective function
                NloptResult result = NloptResult.SUCCESS;
                try
                {
                    result = optimizer.Optimize(parameters, out objectiveMin);
                }
                catch (StopOptimizationException ex)
                {
                    result = NloptResult.SUCCESS;
                    Debug.WriteLine($"\n==========> Optimization stopped: {ex.Message}\n");
                }

                if (result < NloptResult.SUCCESS)
                {
                    Debug.WriteLine($"\n==========> Optimization failed: {result.ToString()}\n");
                    return null;
                }
                #endregion

                // Generate results
                return Results.Get(parameters, objectiveMin ?? -1.0, result, SourceData.Tmax, SourceData.deltaS, forceIdx, SourceData.iteration);
            }
            catch (Exception ex)
            {
                Debug.WriteLine($"\n==========> Error: {ex.Message}\n");
                return null;
            }
            finally
            {
                optimizer?.Dispose();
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
            for (int k = 0; k < SourceData.N; ++k)
            {
                double vk = speed[k];
                double vk1 = speed[k + 1];
                double Fk = force[k];
                double Fk1 = force[k + 1];

                // Time spent on this segment
                double dt = TimeAt(vk, vk1);

                // Average power for this segment
                double P = PowerAt(Fk, vk, Fk1, vk1);

                // Total power
                totalPower += P;
                // Total time
                totalTime += dt;
                // Total fuel consumption (energy)
                totalEnergy += EnergyAt(P, dt);

                // Penalize if the force changes quickly
                cost += c3 * (((Fk1 - Fk) * SourceData.deltaS / SourceData.N) * ((Fk1 - Fk) * SourceData.deltaS / SourceData.N));

                // Penaltize braking mode
                if (Fk < 0 && Fk1 < 0)
                    cost += -c4 * ((Fk + Fk1) / 2.0 * SourceData.deltaS / SourceData.N);
            }

            // Penalize if the total power is too large
            double energyCost = totalEnergy;

            // Penalize if the time deviates from Tmax
            double deltaT = totalTime - SourceData.Tmax;
            double timeCost = EnergyAt(totalPower / SourceData.N, deltaT);

            // Total cost
            cost = deltaT * deltaT;
            //cost = c1 * energyCost + c2 * timeCost;
            //cost = lambda * energyCost + (1.0 - lambda) * timeCost;
            //// Next lambda
            //lambda = deltaT > 0 ? lambda / 2 : (1.0 - lambda) / 2;

            if (SourceData.Iter % SourceData.IterStep == 0)
            {
                int itterRow = SourceData.Iter / SourceData.IterStep;
                SourceData.iteration[itterRow, 0] = $"{cost:F2}";
                SourceData.iteration[itterRow, 1] = $"{totalTime:F2}";
                SourceData.iteration[itterRow, 2] = $"{(totalEnergy / 1.0e3):F2}";

                Debug.WriteLine($"Iteration {SourceData.Iter}: Energy cost = {energyCost:F0} Time cost = {timeCost:F0} Cost = {cost:F0} dTime = {deltaT:F2} Energy = {(totalEnergy / 1.0e3):F2} Lambda = {lambda}");
            }
            SourceData.Iter++;

            //if (Math.Abs(deltaT) < SourceData.dTmax)
            //{
            //    optimizer?.ForceStop();
            //    //throw new StopOptimizationException("The total time is close to the required time.");
            //}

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
            // TODO: Vmin + 2 and + 4 are not good values
            return v - (SourceData.Vmin + 4);
        }
        static double VminLessSpeedAt(double v)
        {
            return SourceData.Vmin - v;
        }
        static double PowerLessPmaxAt(double f, double v)
        {
            double P = Power(f, v);
            return f >= 0
                ? P - SourceData.Pmax
                : SourceData.Pmin - P;
        }

        static double ForceChangingAt(double fk1, double fk, int distanceIdx)
        {
            // To avoid the large force at the start point
            //if (distanceIdx == 0)
            //    return fk - 20;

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
            // Average total power for this segment;
            return (Power(Fk, vk) + Power(Fk1, vk1)) / 2.0;
        }

        public static double EnergyAt(double P, double dt)
        {
            return P * dt; // Energy consumption for this segment
        }

        public static double TimeAt(double startV, double endV)
        {
            return (2.0 * SourceData.deltaS) / (startV + endV);
        }

        public static double Power(double F, double v)
        {
            // Effective power
            double Peff = F * v;
            return F > 0 ? SourceData.Pidle + Peff : SourceData.Pidle;
        }
    }
}
