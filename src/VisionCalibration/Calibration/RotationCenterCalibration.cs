
using System;
using System.Collections.Generic;
using VisionCalibration.Geometry;

namespace VisionCalibration.Calibration
{
    /// <summary>
    /// 旋转中心标定
    /// 根据多个角度下同一特征点的机械坐标拟合圆心
    /// </summary>
    public class RotationCenterCalibration
    {
        public Point2D Center { get; private set; }

        public double Radius { get; private set; }

        public double RmsError { get; private set; }

        public double MaxError { get; private set; }

        public bool IsCalibrated { get; private set; }

        /// <summary>
        /// 执行旋转中心标定
        /// 输入同一特征点在不同旋转角度下的机械坐标
        /// </summary>
        public void Calibrate(IList<Point2D> points)
        {
            if (points == null)
                throw new ArgumentNullException("points");

            if (points.Count < 3)
                throw new ArgumentException("至少需要3个标定点");

            int n = points.Count;

            double meanX = 0;
            double meanY = 0;

            foreach (Point2D p in points)
            {
                if (p == null ||
                    double.IsNaN(p.X) || double.IsInfinity(p.X) ||
                    double.IsNaN(p.Y) || double.IsInfinity(p.Y))
                {
                    throw new ArgumentException("标定点包含无效坐标");
                }

                meanX += p.X;
                meanY += p.Y;
            }

            meanX /= n;
            meanY /= n;

            // 坐标中心化，改善数值稳定性
            double[,] matrix = new double[3, 3];
            double[] target = new double[3];

            foreach (Point2D p in points)
            {
                double x = p.X - meanX;
                double y = p.Y - meanY;

                double[] v = { x, y, 1.0 };
                double z = -(x * x + y * y);

                for (int i = 0; i < 3; i++)
                {
                    target[i] += v[i] * z;

                    for (int j = 0; j < 3; j++)
                        matrix[i, j] += v[i] * v[j];
                }
            }

            // 求解 D、E、F
            double[] result = Solve(matrix, target);

            double d = result[0];
            double e = result[1];
            double f = result[2];

            double centerX = meanX - d / 2.0;
            double centerY = meanY - e / 2.0;

            double radiusSquared =
                (d * d + e * e) / 4.0 - f;

            if (radiusSquared <= 0 ||
                double.IsNaN(radiusSquared) ||
                double.IsInfinity(radiusSquared))
            {
                throw new InvalidOperationException(
                    "圆拟合结果无效");
            }

            Center = new Point2D(centerX, centerY);
            Radius = Math.Sqrt(radiusSquared);

            CalculateError(points);

            IsCalibrated = true;
        }

        /// <summary>
        /// 计算径向残差
        /// </summary>
        private void CalculateError(IList<Point2D> points)
        {
            double sum = 0;
            double max = 0;

            foreach (Point2D p in points)
            {
                double dx = p.X - Center.X;
                double dy = p.Y - Center.Y;

                double distance =
                    Math.Sqrt(dx * dx + dy * dy);

                double error = Math.Abs(distance - Radius);

                sum += error * error;

                if (error > max)
                    max = error;
            }

            RmsError = Math.Sqrt(sum / points.Count);
            MaxError = max;
        }

        /// <summary>
        /// 3阶线性方程组求解
        /// 高斯消元法，带部分主元
        /// </summary>
        private double[] Solve(double[,] matrix, double[] target)
        {
            double[,] a = new double[3, 4];

            for (int i = 0; i < 3; i++)
            {
                for (int j = 0; j < 3; j++)
                    a[i, j] = matrix[i, j];

                a[i, 3] = target[i];
            }

            for (int i = 0; i < 3; i++)
            {
                int pivot = i;

                for (int j = i + 1; j < 3; j++)
                {
                    if (Math.Abs(a[j, i]) >
                        Math.Abs(a[pivot, i]))
                    {
                        pivot = j;
                    }
                }

                if (Math.Abs(a[pivot, i]) < 1e-12)
                {
                    throw new InvalidOperationException(
                        "标定点分布异常，无法拟合圆");
                }

                for (int j = i; j < 4; j++)
                {
                    double temp = a[i, j];
                    a[i, j] = a[pivot, j];
                    a[pivot, j] = temp;
                }

                double divisor = a[i, i];

                for (int j = i; j < 4; j++)
                    a[i, j] /= divisor;

                for (int k = 0; k < 3; k++)
                {
                    if (k == i)
                        continue;

                    double factor = a[k, i];

                    for (int j = i; j < 4; j++)
                        a[k, j] -= factor * a[i, j];
                }
            }

            return new double[]
            {
                a[0, 3],
                a[1, 3],
                a[2, 3]
            };
        }
    }
}
