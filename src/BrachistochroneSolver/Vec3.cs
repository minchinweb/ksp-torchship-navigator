using System;

namespace BrachistochroneSolver
{
    /// <summary>
    /// Double-precision 3-vector. Used instead of a single-precision vector type because
    /// KSP distances reach about 10^11 m, where single precision loses kilometres.
    /// </summary>
    public readonly struct Vec3
    {
        public Vec3(double x, double y, double z)
        {
            X = x;
            Y = y;
            Z = z;
        }

        public double X { get; }

        public double Y { get; }

        public double Z { get; }

        public static Vec3 Zero => new Vec3(0.0, 0.0, 0.0);

        public static Vec3 UnitX => new Vec3(1.0, 0.0, 0.0);

        public double Length => Math.Sqrt(Dot(this, this));

        public static double Dot(Vec3 a, Vec3 b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;

        public static Vec3 Cross(Vec3 a, Vec3 b) => new Vec3(
            a.Y * b.Z - a.Z * b.Y,
            a.Z * b.X - a.X * b.Z,
            a.X * b.Y - a.Y * b.X);

        public static Vec3 operator +(Vec3 a, Vec3 b) => new Vec3(a.X + b.X, a.Y + b.Y, a.Z + b.Z);

        public static Vec3 operator -(Vec3 a, Vec3 b) => new Vec3(a.X - b.X, a.Y - b.Y, a.Z - b.Z);

        public static Vec3 operator -(Vec3 a) => new Vec3(-a.X, -a.Y, -a.Z);

        public static Vec3 operator *(double s, Vec3 v) => new Vec3(s * v.X, s * v.Y, s * v.Z);

        public static Vec3 operator *(Vec3 v, double s) => new Vec3(s * v.X, s * v.Y, s * v.Z);

        public static Vec3 operator /(Vec3 v, double s) => new Vec3(v.X / s, v.Y / s, v.Z / s);
    }
}
