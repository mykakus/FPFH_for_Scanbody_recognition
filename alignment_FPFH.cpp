#include <Eigen/Core>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl/console/print.h>
#include <pcl/features/normal_3d_omp.h>
#include <pcl/features/fpfh_omp.h>
#include <pcl/filters/filter.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/registration/gicp.h>
#include <pcl/filters/uniform_sampling.h>  
#include <pcl/io/vtk_lib_io.h>
#include <pcl/PolygonMesh.h>
#include <pcl/registration/sample_consensus_prerejective.h>
#include <pcl/common/time.h>

#include "polyscope/surface_mesh.h"
#include "polyscope/point_cloud.h"

#include <boost/program_options.hpp>
//#include <pcl/registration/ia_ransac.h>

// Types
typedef pcl::PointNormal PointNT;
typedef pcl::PointCloud<PointNT> PointCloudT;

typedef pcl::FPFHSignature33 FeatureT;
typedef pcl::FPFHEstimationOMP<PointNT, PointNT, FeatureT> FeatureEstimationT;
typedef pcl::PointCloud<FeatureT> FeatureCloudT;
namespace po = boost::program_options;

void Normal_Estimation(PointCloudT::Ptr& cloud)
{
    pcl::NormalEstimationOMP<PointNT, PointNT> nest;
    nest.setKSearch(10);
    nest.setInputCloud(cloud);
    nest.setSearchSurface(cloud);
    nest.compute(*cloud);
}

static void  PC_pol(const std::string& name, const PointCloudT::ConstPtr& cloud) {
    std::vector<glm::vec3> points;
    points.reserve(cloud->points.size()); 
    for (const auto& point : cloud->points) {
        points.emplace_back(point.x, point.y, point.z);
    }
    polyscope::PointCloud* psCloud = polyscope::registerPointCloud(name, points);
    psCloud->setPointRadius(0.0005);
}

static void Mesh_pol(const std::string& name, const pcl::PolygonMesh& mesh) {
    pcl::PointCloud<pcl::PointNormal> vertices;
    pcl::fromPCLPointCloud2(mesh.cloud, vertices);

    std::vector<glm::vec3> points;
    points.reserve(vertices.points.size());
    for (const auto& vertex : vertices.points) {
        points.emplace_back(vertex.x, vertex.y, vertex.z);
    }

    std::vector<std::vector<size_t>> faces;
    for (const auto& polygon : mesh.polygons) {
        std::vector<size_t> face;
        face.reserve(polygon.vertices.size());
        for (const auto& vertex_index : polygon.vertices) {
            face.push_back(vertex_index);
        }
        faces.push_back(face);
    }

    polyscope::registerSurfaceMesh(name, points, faces);
}

PointCloudT::Ptr uniformKeypoints(PointCloudT::ConstPtr surface, float radius)
{
    pcl::UniformSampling<PointNT> us;
    us.setInputCloud(surface);
    us.setRadiusSearch(radius);

    PointCloudT::Ptr kpts(new PointCloudT);
    us.filter(*kpts);
    return kpts;
}

FeatureCloudT::Ptr FPFH_D(PointCloudT::ConstPtr keypoints, PointCloudT::ConstPtr surface, float feature_radius)
{
    FeatureCloudT::Ptr desc(new FeatureCloudT);
    FeatureEstimationT fpfh;
    fpfh.setInputCloud(keypoints);
    fpfh.setSearchSurface(surface);
    fpfh.setInputNormals(surface);
    fpfh.setRadiusSearch(feature_radius);
    fpfh.compute(*desc);
    return desc;
}

std::pair<PointCloudT::Ptr, PointCloudT::Ptr> Indices_finder(PointCloudT::ConstPtr scan_bodis, PointCloudT::Ptr arch, float dist_remove)
{
    pcl::KdTreeFLANN<PointNT> kdtree;
    PointCloudT Trimed;
    PointCloudT::Ptr Trimed_p(new PointCloudT);
    pcl::ExtractIndices<PointNT> extract;

    kdtree.setInputCloud(scan_bodis);
    pcl::PointIndices::Ptr indices_to_remove(new pcl::PointIndices());
    for (size_t i = 0; i < arch->points.size(); ++i)
    {
        PointNT search_point = arch->points[i];
        std::vector<int> nearest_indices(1);
        std::vector<float> nearest_distances(1);
        if (kdtree.nearestKSearch(search_point, 1, nearest_indices, nearest_distances) > 0)
        {
            if (nearest_distances[0] < dist_remove)
            {
                indices_to_remove->indices.push_back(i);
            }
        }
    }
    Trimed = *arch;
    *Trimed_p = Trimed;

    extract.setInputCloud(Trimed_p);
    extract.setIndices(indices_to_remove);
    extract.setNegative(false);
    extract.filter(*Trimed_p);

    // Create a filter to remove the points from the scene cloud
    extract.setInputCloud(arch);
    extract.setIndices(indices_to_remove);
    extract.setNegative(true);
    extract.filter(*arch);

    return {Trimed_p,arch};
}

int
main(int argc, char* argv[])
{
    pcl::console::setVerbosityLevel(pcl::console::L_ERROR); // Since I use type pcl::PointNormal importing files without normals invoke Warning "Faild to find match for field 'normal'"

    double start_time = pcl::getTime(); 
    // Varialbes declared
    PointCloudT::Ptr scanbodis_p(new PointCloudT);
    PointCloudT::Ptr arch_p(new PointCloudT);

    pcl::PolygonMesh arch;
    pcl::PolygonMesh scanbodis;

    pcl::GeneralizedIterativeClosestPoint<PointNT, PointNT> gicp;
    pcl::SampleConsensusPrerejective<PointNT, PointNT, FeatureT> align;

    Eigen::Matrix4f align_trans;
    Eigen::Matrix4f gicp_trans;

    // Parameters
    float kp_radius=0.2f;
    float dist_remove;
    float feature_radius;
    bool plot_poin_cloud;

    // RANSAC
    int para_setMaximumIterations;
    int para_setNumberOfSamples;
    int para_setCorrespondenceRandomness;
    float para_setSimilarityThreshold; 
    float para_setMaxCorrespondenceDistance; 
    float para_setInlierFraction;
    int scan_count;

    std::string parTarget;
    std::string parSource;

    // Define and describe options
    po::options_description desc("Allowed options");
    desc.add_options()
        ("help", "produce help message")
        ("Target", po::value<std::string>(&parTarget)->required(),"Target file directory (STL file format)")
        ("Source", po::value<std::string>(&parSource)->required(),"Source file directory (STL file format)")
        ("scan_count", po::value<int>(&scan_count)->required(),"Number of scans to process")
        ("feature_radius", po::value<float>(&feature_radius)->required(),"Radius used for feature estimation")
        ("downsample_radius", po::value<float>(&kp_radius)->default_value(kp_radius), "Voxel grid downsampling radius")
        ("setMaximumIterations", po::value<int>(&para_setMaximumIterations)->default_value(10000),"Maximum iterations for registration")
        ("setNumberOfSamples", po::value<int>(&para_setNumberOfSamples)->default_value(3),"Number of samples used in RANSAC")
        ("setCorrespondenceRandomness", po::value<int>(&para_setCorrespondenceRandomness)->default_value(30),"Number of nearest neighbors to use for correspondence sampling")
        ("setSimilarityThreshold", po::value<float>(&para_setSimilarityThreshold)->default_value(0.6f),"Similarity threshold for correspondence filtering")
        ("setMaxCorrespondenceDistance", po::value<float>(&para_setMaxCorrespondenceDistance)->default_value(0.2f),"Maximum correspondence distance")
        ("setInlierFraction", po::value<float>(&para_setInlierFraction)->default_value(0.4f),"Required fraction of inliers for RANSAC")
        ("dist_remove", po::value<float>(&dist_remove)->default_value(1),"Distance threshold for removing outliers")
        ("plot_point_cloud", po::value<bool>(&plot_poin_cloud)->default_value(false),"Enable visualization of the point cloud");

    po::variables_map vm;
    try {
        po::store(po::parse_command_line(argc, argv, desc), vm);
        po::notify(vm);
    }
    catch (const po::error& ex) {
        std::cerr << "Error: " << ex.what() << '\n';
        std::cout << desc << '\n';
        return 1;
    }

    pcl::console::print_highlight("----Loading scene and object----\n");
    pcl::io::loadPolygonFileSTL(parTarget.c_str(), arch);
    pcl::io::loadPolygonFileSTL(parSource.c_str(), scanbodis);
    pcl::fromPCLPointCloud2(arch.cloud, *arch_p);
    pcl::fromPCLPointCloud2(scanbodis.cloud, *scanbodis_p);

    // Normals
    Normal_Estimation(arch_p);
    Normal_Estimation(scanbodis_p);

    // Downsample
    pcl::console::print_highlight("----Downsampling----\n");
    auto arch_kp = uniformKeypoints(arch_p, kp_radius);
    auto scanbodis_kp = uniformKeypoints(scanbodis_p, kp_radius);

    // Features OBJECT
    pcl::console::print_highlight("----Estimating SB features----\n");
    auto object_features = FPFH_D(scanbodis_kp, scanbodis_p, feature_radius);

    PointCloudT::Ptr cp_cloud(new PointCloudT);
    
    std::vector<pcl::PolygonMesh> aligned_SB_list;
    std::vector<int> integer_list;

    PointCloudT::Ptr tmp(new PointCloudT);
    for (int i = 0; i < scan_count; i++) {
        pcl::console::print_highlight("----Object %i----\n", i);
        pcl::PolygonMesh copy_SB = scanbodis;
        // Features
        pcl::console::print_highlight("Estimating scene features\n");
        auto scene_features =  FPFH_D(arch_kp, arch_p, feature_radius);
        
        // initial aligment
        pcl::console::print_highlight("Initial aligment\n");
        align.setInputSource(scanbodis_kp);
        align.setSourceFeatures(object_features);
        align.setInputTarget(arch_kp);
        align.setTargetFeatures(scene_features);
        align.setMaximumIterations(para_setMaximumIterations); 
        align.setNumberOfSamples(para_setNumberOfSamples); 
        align.setCorrespondenceRandomness(para_setCorrespondenceRandomness); 
        align.setSimilarityThreshold(para_setSimilarityThreshold); 
        align.setMaxCorrespondenceDistance(para_setMaxCorrespondenceDistance); 
        align.setInlierFraction(para_setInlierFraction);
        align.align(*tmp);
        align_trans = align.getFinalTransformation();
        if (!align.hasConverged()) break;

        // ICP
        pcl::console::print_highlight("Starting GICP alignment\n");
        gicp.setInputSource(scanbodis_p);
        gicp.setInputTarget(arch_p);
        gicp.align(*tmp, align_trans);

        // mesh aligment  
        gicp_trans = gicp.getFinalTransformation();

        pcl::fromPCLPointCloud2(copy_SB.cloud, *cp_cloud);
        pcl::transformPointCloud(*cp_cloud, *cp_cloud, gicp_trans);
        
        // Triming
        pcl::console::print_highlight("Triming\n");
        auto result_trim_OG = Indices_finder(cp_cloud, arch_p, dist_remove);
        auto Trimed_p = result_trim_OG.first;
        arch_p = result_trim_OG.second;
        
        auto result_trim_Indice = Indices_finder(cp_cloud, arch_kp, dist_remove);
        auto Trimed_kp = result_trim_Indice.first;
        arch_kp = result_trim_Indice.second;

        if (plot_poin_cloud)
        {
            polyscope::init();
            PC_pol("Scene", arch_kp);
            PC_pol("Object", Trimed_kp);
            polyscope::show();
            polyscope::removeAllStructures();
        }
        //------------------SECOND ATTEMPT
        pcl::console::print_highlight("Second estimating features\n");
        scene_features = FPFH_D(Trimed_kp, Trimed_p, feature_radius);

        // initial aligment
        pcl::console::print_highlight("Second aligment\n");
        align.setInputSource(scanbodis_kp);
        align.setSourceFeatures(object_features);
        align.setInputTarget(Trimed_kp);
        align.setTargetFeatures(scene_features);
        align.setMaximumIterations(50000);
        align.setNumberOfSamples(3);
        align.setCorrespondenceRandomness(30);
        align.setSimilarityThreshold(0.6);
        align.setMaxCorrespondenceDistance(0.2);
        align.setInlierFraction(0.4);
        align.align(*tmp);
          
        align_trans = align.getFinalTransformation();
        //// ICP
        pcl::console::print_highlight("Starting second GICP alignment\n");
        gicp.setInputSource(scanbodis_p);
        gicp.setInputTarget(Trimed_p);
        gicp.align(*tmp, align_trans);
        
        //// mesh aligment  
        gicp_trans = gicp.getFinalTransformation();

        pcl::fromPCLPointCloud2(copy_SB.cloud, *cp_cloud);
        pcl::transformPointCloud(*cp_cloud, *cp_cloud, gicp_trans);
        pcl::toPCLPointCloud2(*cp_cloud, copy_SB.cloud);

        if (align.hasConverged()) {
            aligned_SB_list.push_back(copy_SB);
            integer_list.push_back(i);
            pcl::console::print_highlight("Alignment passed\n");
            pcl::console::print_highlight("Inliers: %i/%i\n", align.getInliers().size(), scanbodis_kp->size());
        }
        else {
            pcl::console::print_error("Alignment failed!\n");
        }
        cp_cloud->clear();
    }
    double time_elapsed = pcl::getTime() - start_time; 
    int total_seconds = static_cast<int>(time_elapsed);
    int minutes = total_seconds / 60;
    int seconds = total_seconds % 60;


    std::cout <<"Elapsed time (min:seconds): " << minutes << ":" << seconds << std::endl;

    // Result visualization
    polyscope::init();
    Mesh_pol("arch", arch);
    for (size_t i = 0; i < integer_list.size(); ++i)
    {
        std::string str = std::to_string(i);
        Mesh_pol(str, aligned_SB_list[i]);
    }
    polyscope::show();
    polyscope::removeAllStructures();
    return (0);
}