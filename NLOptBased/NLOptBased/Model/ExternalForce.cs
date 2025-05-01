using NLOptBased.Solver;
using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;

namespace NLOptBased.Model
{
    internal class ExternalForce
    {
        /*
         https://en.wikipedia.org/wiki/Rail_vehicle_resistance
         */
        public static double Resistance(double v)
        {
            //const double a = 6.5, b = 320, c = 0.046, d = 0.096, n = 4; // Davise
            //const double w = m / n;
            //return (a + b / (w * n) + c * v + d * v * v / (w * n)) * m * 1.0e-3; // kN

            const double a = 0.7, b = 3.0, c = 0.09, d = 0.002; // USSR
            const double q0 = SourceData.m / 4;
            const double A = a + b / q0;
            const double B = c / q0;
            const double C = d / q0;
            const double g = 9.81;
            return (A + B * v + C * v * v) * SourceData.m * g * 1.0e-3; // kN

            /*const double a = 1000;
            const double b = 30;
            const double c = 2;
            return (a + b * v + c * v * v) * 1.0e-3;    // kN*/
        }
    }
}
