using System;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Runtime.Serialization;
using System.Runtime.Serialization.Json;

namespace SmartGridAnimation
{
    [DataContract]
    internal sealed class MlModel
    {
        [DataMember(IsRequired = true)] public int schema_version;
        [DataMember(IsRequired = true)] public string[] feature_names;
        [DataMember(IsRequired = true)] public string[] regime_names;
        [DataMember(IsRequired = true)] public Network mlp_classifier;
        [DataMember(IsRequired = true)] public Baseline anomaly_detector;
        [DataMember(IsRequired = true)] public double[][] markov_transition;
        [DataMember(IsRequired = true)] public Forecast forecaster;

        internal const string FileName = "smartgrid_ml_model.json";

        internal static MlModel Load(string path, out string source)
        {
            if (File.Exists(path))
            {
                try
                {
                    using (Stream input = File.OpenRead(path))
                    {
                        MlModel external = Read(input);
                        source = path;
                        return external;
                    }
                }
                catch (Exception ex)
                {
                    if (!(ex is IOException || ex is SerializationException || ex is UnauthorizedAccessException
                          || ex is InvalidDataException || ex is System.Xml.XmlException)) throw;
                    source = "内置模型（外部文件加载失败：" + ex.Message + "）";
                }
            }
            else source = "内置模型";
            using (Stream input = Assembly.GetExecutingAssembly().GetManifestResourceStream(FileName))
                return Read(input);
        }

        private static bool Finite(double x)
        {
            return !double.IsNaN(x) && !double.IsInfinity(x);
        }

        private static bool Vector(double[] values, int count)
        {
            return values != null && values.Length == count && values.All(Finite);
        }

        private static bool Matrix(double[][] rows, int height, int width)
        {
            return rows != null && rows.Length == height && rows.All(row => Vector(row, width));
        }

        private static MlModel Read(Stream input)
        {
            if (input == null) throw new InvalidDataException("缺少内置模型资源");
            MlModel m = (MlModel)new DataContractJsonSerializer(typeof(MlModel)).ReadObject(input);
            string[] features = new string[] { "rms_x_g", "rms_y_g", "rms_z_g", "total_rms_g", "peak_x_g", "peak_y_g", "peak_z_g", "max_peak_g", "crest_factor_max", "wave_kurtosis_yz", "main_freq_hz", "freq_valid_ratio", "yz_energy_balance", "yz_planar_coupling", "attitude_tilt_deg", "rms_trend_slope_gps" };
            string[] regimes = new string[] { "Stationary", "MicroVibration", "Galloping", "TransientImpact", "AttitudeTilt" };
            if (m == null || m.schema_version != 1 || m.feature_names == null ||
                !features.SequenceEqual(m.feature_names) || m.regime_names == null ||
                !regimes.SequenceEqual(m.regime_names))
                throw new InvalidDataException("模型版本、特征或类别顺序不匹配");
            Network n = m.mlp_classifier;
            Baseline b = m.anomaly_detector;
            Forecast f = m.forecaster;
            if (n == null || n.input_dim != 16 || n.hidden_dim != 24 || n.num_classes != 5 ||
                !Vector(n.feature_mean, 16) || !Vector(n.feature_std, 16) || n.feature_std.Any(x => x <= 0) ||
                !Matrix(n.w1, 24, 16) || !Vector(n.b1, 24) || !Matrix(n.w2, 5, 24) || !Vector(n.b2, 5) ||
                b == null || b.active_indices == null || b.active_indices.Length == 0 ||
                b.active_indices.Any(i => i < 0 || i >= 16) ||
                !Vector(b.mean, b.active_indices.Length) || !Vector(b.scale, b.active_indices.Length) ||
                b.scale.Any(x => x <= 0) || !Finite(b.sigma_d) || b.sigma_d <= 0 ||
                !Finite(b.deadzone_d) || b.deadzone_d < 0 || !Matrix(m.markov_transition, 5, 5) ||
                m.markov_transition.Any(row => row.Any(x => x < 0) || Math.Abs(1.0 - row.Sum()) > 0.001) ||
                f == null || !(f.alpha > 0 && f.alpha <= 1 && f.beta > 0 && f.beta <= 1 && f.horizon_s == 5))
                throw new InvalidDataException("模型维度或数值无效");
            return m;
        }
    }

    [DataContract]
    internal sealed class Network
    {
        [DataMember(IsRequired = true)] public int input_dim;
        [DataMember(IsRequired = true)] public int hidden_dim;
        [DataMember(IsRequired = true)] public int num_classes;
        [DataMember(IsRequired = true)] public double[] feature_mean;
        [DataMember(IsRequired = true)] public double[] feature_std;
        [DataMember(IsRequired = true)] public double[] b1;
        [DataMember(IsRequired = true)] public double[] b2;
        [DataMember(IsRequired = true)] public double[][] w1;
        [DataMember(IsRequired = true)] public double[][] w2;
    }

    [DataContract]
    internal sealed class Baseline
    {
        [DataMember(IsRequired = true)] public int[] active_indices;
        [DataMember(IsRequired = true)] public double[] mean;
        [DataMember(IsRequired = true)] public double[] scale;
        [DataMember(IsRequired = true)] public double sigma_d;
        [DataMember(IsRequired = true)] public double deadzone_d;
    }

    [DataContract]
    internal sealed class Forecast
    {
        [DataMember(IsRequired = true)] public double alpha;
        [DataMember(IsRequired = true)] public double beta;
        [DataMember(IsRequired = true)] public double horizon_s;
    }
}
