#ifndef SCENE_H
#define SCENE_H
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_ros/point_cloud.h>
#include <pcl/conversions.h>
#include <unordered_set>
#include <Eigen/Dense>

#define UAV_GENEOUS 0
#define OMNI_GENEOUS 1

typedef pcl::PointXYZ PointType;
typedef pcl::PointCloud<PointType> PointCloud;
typedef PointCloud::Ptr CloudPtr;
typedef std::string string;
extern std::ofstream outFile_log;
extern std::ofstream loop_trans_log;
extern std::ofstream frame_id_log;
struct EIGEN_ALIGN16 Corr {
    float corr[6];  
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};  // 16字节对齐，确保与 PCL 和 Eigen 兼容

POINT_CLOUD_REGISTER_POINT_STRUCT(Corr,
                                  (float[6], corr, corr)
)
struct EIGEN_ALIGN16 Tran {
    float tran[4];  
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};  // 16字节对齐，确保与 PCL 和 Eigen 兼容

POINT_CLOUD_REGISTER_POINT_STRUCT(Tran,
                                  (float[4], tran, tran)
)

struct Pose7F{
    float x;
    float y;
    float z;
    float qx;
    float qy;
    float qz;
    float qw;
    double timestamp;
};
struct Pose6F{
    float x;
    float y;
    float z;
    float roll;
    float pitch;
    float yaw;
    double timestamp;
};

struct Pose3F{
    float x;
    float y;
    float z;
    double timestamp;
};

struct Scene
{
    CloudPtr Scene_pc_ = CloudPtr(new PointCloud);
    CloudPtr dense_pc_ = CloudPtr(new PointCloud);
    // Pose7F odom_pose;
    Eigen::Matrix4f scene_pose;
    PointCloud keyframe;
    // Eigen::Matrix4f scene_to_odom;
    // Pose3F odom3f;
    // Pose6F scene_pose;
    //std::shared_ptr<pcl::PointCloud<FEATURE>> feature_;
    CloudPtr sparse_pc_ = CloudPtr(new PointCloud);
    int keyframe_idx;
    int frame_id;
    int scene_idx;
    int geneous;

    double timestamp;
};
struct SceneCfg{
    string sub_lidar_topic;
    string sub_odom_topic;
    string pub_scene_topic;
    string pub_odom_topic;
    int queue_length; 
    int geneous;
    double radius;
    float init_z;
    float DownSampleSize_xy;
    float DownSampleSize_z;
    float blind;
    bool ground_remove;
    int groud_remove_th;
    float groud_remove_resolution;
    float sample_dis;
    bool Scene_circle;
    bool data_save_en;
    string data_save_dir;
};
struct MatchCfg{
    SceneCfg uav_cfg;
    SceneCfg omni_cfg;
    string sub_corrs_topic;
    string sub_trans_topic;
    string sub_uav_spc_topic;
    string sub_omni_spc_topic;
    string pub_global_T_topic;
    float singleloop_th_ratio;
    float single_loop_first_score_th;
    float single_loop_second_score_th;
    float cross_loop_first_score_th;
    float cross_loop_second_score_th;
    float score_voxel_size;
    float pf_resolution;
    float check_angel_esp;
    float check_t_esp;
    int check_cross_begin_num;
    string MergeMap_save_dir;
};
struct OptimizerCfg{
    double PriorNoiseScore;
    double LoopNoiseScore;
    double OdomNoiseScore;
    double Huber_delta;
    int relinearizeSkip;
    double relinearizeThreshold;
    string pose_save_dir;
};

template<typename PointT>
class MyVoxelGrid
{
private:
    using Cloud = pcl::PointCloud<PointT>;
    using CloudPtr = typename Cloud::Ptr;

    Eigen::Vector3f leaf_size_; 
    CloudPtr input_cloud_;    
    bool has_input_ = false;

    struct VoxelIndexHash {
        size_t operator()(const Eigen::Vector3i& v) const {
            size_t seed = 0;
            seed ^= std::hash<int>()(v.x()) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
            seed ^= std::hash<int>()(v.y()) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
            seed ^= std::hash<int>()(v.z()) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
            return seed;
        }
    };

    struct VoxelData {
        int count = 0;
        Eigen::Vector3f sum = Eigen::Vector3f::Zero();
    };

public:
    MyVoxelGrid()
    {
        input_cloud_.reset(new Cloud());
    }

    void setLeafSize(float res_x, float res_y, float res_z)
    {
        leaf_size_ = Eigen::Vector3f(res_x, res_y, res_z);
    }   

    void setInputCloud(const CloudPtr& cloud)
    {
        input_cloud_.reset(new Cloud(*cloud));
        has_input_ = true;
    }

    void filter(Cloud& output)
    {
        if (!has_input_) {
            std::cerr << "MyVoxelGrid: no input cloud!" << std::endl;
            return;
        }

        output.clear();
        std::unordered_map<Eigen::Vector3i, VoxelData, VoxelIndexHash> voxel_map;

        for (const auto& pt : input_cloud_->points)
        {
            if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z))
                continue;

            int vi = static_cast<int>(std::floor(pt.x / leaf_size_.x()));
            int vj = static_cast<int>(std::floor(pt.y / leaf_size_.y()));
            int vk = static_cast<int>(std::floor(pt.z / leaf_size_.z()));
            Eigen::Vector3i idx(vi, vj, vk);

            voxel_map[idx].count++;
            voxel_map[idx].sum += Eigen::Vector3f(pt.x, pt.y, pt.z);
        }

        output.reserve(voxel_map.size());

        for (const auto& [idx, data] : voxel_map)
        {
            PointT pt;
            pt.x = data.sum.x() / data.count;
            pt.y = data.sum.y() / data.count;
            pt.z = data.sum.z() / data.count;
            output.push_back(pt);
        }
    }
};


#endif
