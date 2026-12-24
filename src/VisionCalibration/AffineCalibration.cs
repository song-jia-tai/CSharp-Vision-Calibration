
using System;
using System.Collections.Generic;

namespace VisionCalibration
{
    /// <summary>
    /// 二维点
    /// </summary>
    public struct Point2D
    {
        public double X { get; set; }
        public double Y { get; set; }

        public Point2D(double x, double y)
        {
            X = x;
            Y = y;
        }
    }

    /// <summary>
    /// 仿射标定结果
    /// </summary>
    public class AffineCalibrationResult
    {
        public double A { get; set; }
        public double B { get; set; }
        public double C { get; set; }

        public double D { get; set; }
        public double E { get; set; }
        public double F { get; set; }

        public double RmsError { get; set; }

        public int PointCount { get; set; }

        public Point2D PixelToWorld(Point2D pixel)
        {
            return new Point2D(
                A * pixel.X + B * pixel.Y + C,
                D * pixel.X + E * pixel.Y + F
            );
        }

        public Point2D WorldToPixel(Point2D world)
        {
            double det = A * E - B * D;

            if (Math.Abs(det) < 1e-12)
                throw new InvalidOperationException("仿射矩阵不可逆");

            double x = world.X - C;
            double y = world.Y - F;

            return new Point2D(
                (E * x - B * y) / det,
                (-D * x + A * y) / det
            );
        }
    }

    /// <summary>
    /// 二维仿射标定
    /// </summary>
    public static class AffineCalibration
    {
        public static AffineCalibrationResult Calibrate(
            IList<Point2D> pixelPoints,
            IList<Point2D> worldPoints)
        {
            if (pixelPoints == null || worldPoints == null)
                throw new ArgumentNullException("标定点不能为空");

            if (pixelPoints.Count != worldPoints.Count)
                throw new ArgumentException("两组标定点数量必须一致");

            if (pixelPoints.Count < 3)
                throw new ArgumentException("至少需要3组标定点");

            int n = pixelPoints.Count;

            double[,] matrix = new double[3, 3];
            double[] bx = new double[3];
            double[] by = new double[3];

            for (int i = 0; i < n; i++)
            {
                double x = pixelPoints[i].X;
                double y = pixelPoints[i].Y;

                double[] v = { x, y, 1 };

                for (int r = 0; r < 3; r++)
                {
                    for (int c = 0; c < 3; c++)
                        matrix[r, c] += v[r] * v[c];

                    bx[r] += v[r] * worldPoints[i].X;
                    by[r] += v[r] * worldPoints[i].Y;
                }
            }

            double[] sx = Solve(matrix, bx);
            double[] sy = Solve(matrix, by);

            AffineCalibrationResult result =
                new AffineCalibrationResult
                {
                    A = sx[0],
                    B = sx[1],
                    C = sx[2],

                    D = sy[0],
                    E = sy[1],
                    F = sy[2],

                    PointCount = n
                };

            double errorSum = 0;

            for (int i = 0; i < n; i++)
            {
                Point2D predicted =
                    result.PixelToWorld(pixelPoints[i]);

                double dx = predicted.X - worldPoints[i].X;
                double dy = predicted.Y - worldPoints[i].Y;

                errorSum += dx * dx + dy * dy;
            }

            result.RmsError = Math.Sqrt(errorSum / n);

            return result;
        }

        private static double[] Solve(double[,] matrix, double[] b)
        {
            double[,] m = new double[3, 4];

            for (int i = 0; i < 3; i++)
            {
                for (int j = 0; j < 3; j++)
                    m[i, j] = matrix[i, j];

                m[i, 3] = b[i];
            }

            for (int i = 0; i < 3; i++)
            {
                int maxRow = i;

                for (int k = i + 1; k < 3; k++)
                {
                    if (Math.Abs(m[k, i]) >
                        Math.Abs(m[maxRow, i]))
                        maxRow = k;
                }

                if (Math.Abs(m[maxRow, i]) < 1e-12)
                    throw new InvalidOperationException(
                        "标定点分布异常，无法计算仿射矩阵");

                for (int j = i; j < 4; j++)
                {
                    double temp = m[i, j];
                    m[i, j] = m[maxRow, j];
                    m[maxRow, j] = temp;
                }

                double pivot = m[i, i];

                for (int j = i; j < 4; j++)
                    m[i, j] /= pivot;

                for (int k = 0; k < 3; k++)
                {
                    if (k == i) continue;

                    double factor = m[k, i];

                    for (int j = i; j < 4; j++)
                        m[k, j] -= factor * m[i, j];
                }
            }

            return new double[]
            {
                m[0, 3],
                m[1, 3],
                m[2, 3]
            };
        }
    }
}
