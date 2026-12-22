
using System;
using System.Collections.Generic;

namespace VisionCalibration.Calibration
{
    /// <summary>
    /// 二维仿射标定
    /// 支持像素坐标与机械坐标之间的转换
    /// </summary>
    public class AffineCalibration
    {
        // X = A0 + A1*u + A2*v
        // Y = B0 + B1*u + B2*v

        public double A0 { get; private set; }
        public double A1 { get; private set; }
        public double A2 { get; private set; }

        public double B0 { get; private set; }
        public double B1 { get; private set; }
        public double B2 { get; private set; }

        public double RmsError { get; private set; }

        public double MaxError { get; private set; }

        public bool IsCalibrated { get; private set; }

        /// <summary>
        /// 执行仿射标定
        /// </summary>
        public void Calibrate(
            IList<Geometry.Point2D> pixelPoints,
            IList<Geometry.Point2D> machinePoints)
        {
            if (pixelPoints == null || machinePoints == null)
                throw new ArgumentNullException("标定点不能为空");

            if (pixelPoints.Count != machinePoints.Count)
                throw new ArgumentException("两组标定点数量不一致");

            if (pixelPoints.Count < 3)
                throw new ArgumentException("至少需要3组标定点");

            int n = pixelPoints.Count;

            double[,] matrix = new double[3, 3];
            double[] targetX = new double[3];
            double[] targetY = new double[3];

            for (int i = 0; i < n; i++)
            {
                double u = pixelPoints[i].X;
                double v = pixelPoints[i].Y;

                double x = machinePoints[i].X;
                double y = machinePoints[i].Y;

                if (double.IsNaN(u) || double.IsInfinity(u) ||
                    double.IsNaN(v) || double.IsInfinity(v) ||
                    double.IsNaN(x) || double.IsInfinity(x) ||
                    double.IsNaN(y) || double.IsInfinity(y))
                    throw new ArgumentException("标定点包含无效数值");

                double[] p = { 1.0, u, v };

                for (int r = 0; r < 3; r++)
                {
                    targetX[r] += p[r] * x;
                    targetY[r] += p[r] * y;

                    for (int c = 0; c < 3; c++)
                        matrix[r, c] += p[r] * p[c];
                }
            }

            double[] ax = Solve(matrix, targetX);
            double[] by = Solve(matrix, targetY);

            A0 = ax[0];
            A1 = ax[1];
            A2 = ax[2];

            B0 = by[0];
            B1 = by[1];
            B2 = by[2];

            IsCalibrated = true;

            CalculateError(pixelPoints, machinePoints);
        }

        /// <summary>
        /// 像素坐标转换为机械坐标
        /// </summary>
        public Geometry.Point2D PixelToMachine(
            Geometry.Point2D pixel)
        {
            CheckCalibration();

            if (pixel == null)
                throw new ArgumentNullException("pixel");

            double x = A0 + A1 * pixel.X + A2 * pixel.Y;
            double y = B0 + B1 * pixel.X + B2 * pixel.Y;

            return new Geometry.Point2D(x, y);
        }

        /// <summary>
        /// 机械坐标转换为像素坐标
        /// </summary>
        public Geometry.Point2D MachineToPixel(
            Geometry.Point2D machine)
        {
            CheckCalibration();

            if (machine == null)
                throw new ArgumentNullException("machine");

            double det = A1 * B2 - A2 * B1;

            if (Math.Abs(det) < 1e-12)
                throw new InvalidOperationException("变换矩阵不可逆");

            double dx = machine.X - A0;
            double dy = machine.Y - B0;

            double u = (dx * B2 - A2 * dy) / det;
            double v = (A1 * dy - dx * B1) / det;

            return new Geometry.Point2D(u, v);
        }

        /// <summary>
        /// 计算标定误差
        /// RMS为二维径向误差的均方根
        /// </summary>
        private void CalculateError(
            IList<Geometry.Point2D> pixels,
            IList<Geometry.Point2D> machines)
        {
            double sum = 0;
            double max = 0;

            for (int i = 0; i < pixels.Count; i++)
            {
                Geometry.Point2D result =
                    PixelToMachine(pixels[i]);

                double dx = result.X - machines[i].X;
                double dy = result.Y - machines[i].Y;

                double error = Math.Sqrt(dx * dx + dy * dy);

                sum += error * error;

                if (error > max)
                    max = error;
            }

            RmsError = Math.Sqrt(sum / pixels.Count);
            MaxError = max;
        }

        /// <summary>
        /// 求解3阶线性方程组
        /// 使用高斯消元和部分主元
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
                    if (Math.Abs(a[j, i]) > Math.Abs(a[pivot, i]))
                        pivot = j;
                }

                if (Math.Abs(a[pivot, i]) < 1e-12)
                    throw new InvalidOperationException(
                        "标定点分布异常，无法求解");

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

        private void CheckCalibration()
        {
            if (!IsCalibrated)
                throw new InvalidOperationException(
                    "请先执行标定");
        }
    }
}
