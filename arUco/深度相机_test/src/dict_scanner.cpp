/**
 * ArUco 字典诊断工具
 * 
 * 遍历所有ArUco字典，找出哪个字典能检测到你的marker
 * 用于排查检测不到marker的问题
 */

#include <librealsense2/rs.hpp>
#include <opencv2/opencv.hpp>
#include <opencv2/objdetect/aruco_detector.hpp>
#include <opencv2/objdetect/aruco_dictionary.hpp>
#include <iostream>
#include <vector>
#include <string>

struct DictInfo {
    cv::aruco::PredefinedDictionaryType type;
    std::string name;
};

int main() try
{
    // 所有可用字典
    std::vector<DictInfo> dicts = {
        {cv::aruco::DICT_4X4_50,     "DICT_4X4_50"},
        {cv::aruco::DICT_4X4_100,    "DICT_4X4_100"},
        {cv::aruco::DICT_4X4_250,    "DICT_4X4_250"},
        {cv::aruco::DICT_4X4_1000,   "DICT_4X4_1000"},
        {cv::aruco::DICT_5X5_50,     "DICT_5X5_50"},
        {cv::aruco::DICT_5X5_100,    "DICT_5X5_100"},
        {cv::aruco::DICT_5X5_250,    "DICT_5X5_250"},
        {cv::aruco::DICT_5X5_1000,   "DICT_5X5_1000"},
        {cv::aruco::DICT_6X6_50,     "DICT_6X6_50"},
        {cv::aruco::DICT_6X6_100,    "DICT_6X6_100"},
        {cv::aruco::DICT_6X6_250,    "DICT_6X6_250"},
        {cv::aruco::DICT_6X6_1000,   "DICT_6X6_1000"},
        {cv::aruco::DICT_7X7_50,     "DICT_7X7_50"},
        {cv::aruco::DICT_7X7_100,    "DICT_7X7_100"},
        {cv::aruco::DICT_7X7_250,    "DICT_7X7_250"},
        {cv::aruco::DICT_7X7_1000,   "DICT_7X7_1000"},
        {cv::aruco::DICT_ARUCO_ORIGINAL, "DICT_ARUCO_ORIGINAL"},
        {cv::aruco::DICT_APRILTAG_16h5,  "DICT_APRILTAG_16h5"},
        {cv::aruco::DICT_APRILTAG_25h9,  "DICT_APRILTAG_25h9"},
        {cv::aruco::DICT_APRILTAG_36h10, "DICT_APRILTAG_36h10"},
        {cv::aruco::DICT_APRILTAG_36h11, "DICT_APRILTAG_36h11"},
    };

    // RealSense 设置
    rs2::pipeline pipe;
    rs2::config cfg;
    cfg.enable_stream(RS2_STREAM_COLOR, 640, 480, RS2_FORMAT_BGR8, 30);
    pipe.start(cfg);

    // 丢弃前30帧 (让相机稳定)
    for (int i = 0; i < 30; i++) pipe.wait_for_frames();

    std::cout << "============================================" << std::endl;
    std::cout << "  ArUco 字典诊断工具" << std::endl;
    std::cout << "============================================" << std::endl;
    std::cout << "请将ArUco码放在相机前方" << std::endl;
    std::cout << "按任意键开始扫描，按 q 退出" << std::endl;
    std::cout << "============================================\n" << std::endl;

    while (true) {
        rs2::frameset frameset = pipe.wait_for_frames();
        rs2::video_frame color_frame = frameset.get_color_frame();
        
        cv::Mat image(cv::Size(640, 480), CV_8UC3,
                      (void*)color_frame.get_data(), cv::Mat::AUTO_STEP);
        cv::Mat display = image.clone();

        // 在画面上显示提示
        cv::putText(display, "Press SPACE to scan all dictionaries", cv::Point(10, 30),
                    cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 255, 255), 2);
        cv::putText(display, "Press 'q' to quit", cv::Point(10, 60),
                    cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 255, 255), 2);

        // 实时用当前选中的字典检测并显示
        cv::imshow("ArUco Dict Scanner", display);

        char key = (char)cv::waitKey(1);
        if (key == 'q' || key == 27) break;

        if (key == ' ') {
            std::cout << "\n>>> 开始扫描所有字典...\n" << std::endl;
            
            // 采集多帧取最佳结果
            cv::Mat scan_image = image.clone();
            
            std::cout << "字典名称                    | 检测到 | ID列表" << std::endl;
            std::cout << "----------------------------+--------+------------------" << std::endl;

            for (const auto& dict_info : dicts) {
                cv::aruco::Dictionary dictionary = 
                    cv::aruco::getPredefinedDictionary(dict_info.type);
                cv::aruco::DetectorParameters params;
                params.cornerRefinementMethod = cv::aruco::CORNER_REFINE_SUBPIX;
                
                cv::aruco::ArucoDetector detector(dictionary, params);

                std::vector<int> ids;
                std::vector<std::vector<cv::Point2f>> corners;
                std::vector<std::vector<cv::Point2f>> rejected;
                detector.detectMarkers(scan_image, corners, ids, rejected);

                // 格式化输出
                printf("%-28s | %4zu   | ", dict_info.name.c_str(), ids.size());
                if (!ids.empty()) {
                    std::cout << "\033[32m";  // 绿色
                    for (size_t i = 0; i < ids.size(); i++) {
                        if (i > 0) std::cout << ", ";
                        std::cout << ids[i];
                    }
                    std::cout << "\033[0m";  // 重置颜色
                    
                    // 在图片上绘制结果
                    cv::Mat result = scan_image.clone();
                    cv::aruco::drawDetectedMarkers(result, corners, ids);
                    std::string win_name = "Match: " + dict_info.name;
                    cv::putText(result, dict_info.name + " - IDs found!", 
                               cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 
                               0.7, cv::Scalar(0, 255, 0), 2);
                    cv::imshow(win_name, result);
                }
                std::cout << std::endl;
            }

            std::cout << "\n>>> 扫描完成! 查看上面哪个字典检测到了marker" << std::endl;
            std::cout << ">>> 按任意键继续...\n" << std::endl;
            cv::waitKey(0);
            
            // 关闭匹配窗口
            for (const auto& dict_info : dicts) {
                cv::destroyWindow("Match: " + dict_info.name);
            }
        }
    }

    pipe.stop();
    cv::destroyAllWindows();
    return 0;
}
catch (const rs2::error& e) {
    std::cerr << "RealSense 错误: " << e.get_failed_function() 
              << "(" << e.get_failed_args() << "): " << e.what() << std::endl;
    return 1;
}
catch (const std::exception& e) {
    std::cerr << "异常: " << e.what() << std::endl;
    return 1;
}
