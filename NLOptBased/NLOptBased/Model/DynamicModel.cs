using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;
using NLOptBased.Model;
using NLOptBased.Solver;

namespace NLOptBased.Model
{
    internal class DynamicModel
    {
        // Dynamics train model based on Newton's second law v[i+1] = SQRT(v[i]^2 + 2 * a[i] * dS)
        public static double Model(double[] parameters, int k)
        {
            if (k == SourceData.N)
                // It's impossible to calculate (predict) the speed after the end point
                return 0;

            double[] speed = parameters.Take(SourceData.N + 1).ToArray();
            double[] force = parameters.Skip(SourceData.N + 1).Take(SourceData.N + 1).ToArray();

            double vk = speed[k];
            double vk1 = speed[k + 1];
            double Fk = force[k];
            double Fk1 = force[k + 1];

            double Rk = ExternalForce.Resistance(vk);
            double Rk1 = ExternalForce.Resistance(vk1);

            double aAverage = (Fk - Rk + Fk1 - Rk1) / 2.0 / SourceData.m;
            //double expected_vk1 = Math.Sqrt(Math.Max(vk * vk + 2.0 * deltaS * aAverage, 0));  // To prevent negative values
            double expected_vk1 = Math.Sqrt(Math.Abs(vk * vk + 2.0 * SourceData.deltaS * aAverage));       // To prevent negative values
            double residual = vk1 - expected_vk1;

            //double aAverage = (Fk - Rk) / m;
            //double deltaT = deltaS / ((vk + vk1) / 2.0);
            //double expected_vk1 = vk + aAverage * deltaT;
            //double residual = vk1 - expected_vk1;

            return residual;
        }
    }
}
