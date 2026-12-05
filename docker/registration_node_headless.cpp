// Headless copy of src/node/registration_node.cpp (replication helper).
// Identical pipeline (addNoise -> initial guess -> ExG filter -> environment
// models -> CPM dense matching + CPD affine -> final refinement -> write
// result file), but without the PCL visualizer that blocks forever at the end.
#include "../pointcloud_handler/pointcloud_aligner.h"

using namespace std;

int main(int argc, char **argv) {

    if(argc < 6) {
        cerr << " registration_node_headless <params_file.yaml> <Scale_Mag> <GPS_Noise_Mag> <Yaw_Noise_Mag> <Exp_ID>" << "\n";
        std::exit(1);
    }

    string yaml_filename = argv[1];
    std::string mov_cloud = "moving_cloud";
    std::string fix_cloud = "fixed_cloud";

    PointCloudAligner pclAligner;
    pclAligner.initFromYaml(yaml_filename);
    pclAligner.loadFromDisk(fix_cloud, mov_cloud);

    float scaleMag = stof(string(argv[2]))/100;
    float TranslNoiseMag = stof(string(argv[3]))/100;
    float YawNoiseMag = stof(string(argv[4]))/10;
    string ExpIDStr = argv[5];

    pclAligner.addNoise( mov_cloud, scaleMag, TranslNoiseMag, YawNoiseMag );
    pclAligner.computeAndApplyInitialRelativeGuess(fix_cloud, mov_cloud);
    pclAligner.computeExGFilteredPointCloud(mov_cloud, Vector3i(0,0,255));
    pclAligner.computeExGFilteredPointCloud(fix_cloud, Vector3i(255,0,0));
    pclAligner.computeEnvironmentalModels(mov_cloud, fix_cloud);
    pclAligner.Match(fix_cloud, mov_cloud, pclAligner.getInitMovScale(), ExpIDStr, cv::Size(1300,1300) );

    cerr << "[headless] registration finished\n";
    return 0;
}
