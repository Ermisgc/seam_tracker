// License: Apache 2.0. See LICENSE file in root directory.
// Copyright(c) 2017 Intel Corporation. All Rights Reserved.
#include <librealsense2/rs.hpp>
#include <iostream>
#include <sstream>
#include <iomanip>
#include <thread>
#include <fstream>
#include <opencv2/opencv.hpp>

void metadata_to_csv(const rs2::frame& frm, const std::string& filename) {
    std::ofstream csv;

    csv.open(filename);

    //    std::cout << "Writing metadata to " << filename << endl;
    csv << "Stream," << rs2_stream_to_string(frm.get_profile().stream_type()) << "\nMetadata Attribute,Value\n";

    // Record all the avastbi_write_pngilable metadata attributes
    for (size_t i = 0; i < RS2_FRAME_METADATA_COUNT; i++)
    {
        if (frm.supports_frame_metadata((rs2_frame_metadata_value)i))
        {
            csv << rs2_frame_metadata_to_string((rs2_frame_metadata_value)i) << ","
                << frm.get_frame_metadata((rs2_frame_metadata_value)i) << "\n";
        }
    }

    csv.close();
}

int main(int argc, char * argv[]) try
{
    rs2::log_to_console(RS2_LOG_SEVERITY_ERROR);
    window app(1280, 720, "RealSense Capture Example");

    rs2::colorizer color_map;
    rs2::rates_printer printer;
    rs2::pipeline pipe;
    pipe.start();

    int save_id = 0;

    while (app)
    {
        rs2::frameset frames =
            pipe.wait_for_frames()
            .apply_filter(printer)
            .apply_filter(color_map);

        // 显示界面
        app.show(frames);

        rs2::align align_to_color(RS2_STREAM_COLOR);
        frames = align_to_color.process(frames);
        // ------------------------------
        // 检测按键 F -> 保存数据
        // ------------------------------
        if (glfwGetKey(app, GLFW_KEY_F) == GLFW_PRESS)
        {
            for (auto&& frame : frames)
            {
                // We can only save video frames as pngs, so we skip the rest
                if (auto vf = frame.as<rs2::video_frame>())
                {
                    auto stream = frame.get_profile().stream_type();
                    // Use the colorizer to get an rgb image for the depth stream
                    if (vf.is<rs2::depth_frame>()) vf = color_map.process(frame);
                    
                    // Write images to disk
                    std::stringstream png_file;
                    png_file << "./data/" << vf.get_profile().stream_name() << save_id << ".png";
                    stbi_write_png(png_file.str().c_str(), vf.get_width(), vf.get_height(),
                                vf.get_bytes_per_pixel(), vf.get_data(), vf.get_stride_in_bytes());
                    std::cout << "Saved " << png_file.str() << std::endl;

                    // Record per-frame metadata for UVC streams
                    std::stringstream csv_file;
                    csv_file << "./data/" << vf.get_profile().stream_name() << save_id
                            << "-metadata.csv";
                    metadata_to_csv(vf, csv_file.str());
                }
            }
            
            auto depth_frame = frames.get_depth_frame();
            // auto color_frame = frames.get_color_frame();

            // int w_color = color_frame.get_width();
            // int h_color = color_frame.get_height();
            int w_depth = depth_frame.get_width();
            int h_depth = depth_frame.get_height();

            std::stringstream ss1, ss2, ss3;
            ss1 << "./data/color_" << save_id << ".png";
            ss2 << "./data/depth_" << save_id << ".png";
            ss3 << "./data/depth_color_" << save_id << ".png";

            // // 保存彩色图（RGB）
            // stbi_write_png(
            //     ss1.str().c_str(),
            //     w_color, h_color, 3,   // RGB
            //     color_frame.get_data(),
            //     w_color * 3
            // );

            // 保存深度原图（16 位）
            // stbi_write_png(
            //     ss2.str().c_str(),
            //     w_depth, h_depth, 2,   // Y16 (16bit depth)
            //     depth_frame.get_data(),
            //     w_depth * 2
            // );
            cv::Mat depth16(h_depth, w_depth, CV_16UC1, (void *)depth_frame.get_data());
            cv::imwrite(ss2.str(), depth16);

            // std::cout << "Saved images: " 
            //           << ss1.str() << ", "
            //           << ss2.str() << ", "
            //           << ss3.str()
            //           << std::endl;

            save_id++;
            // 防止重复触发
            std::this_thread::sleep_for(std::chrono::milliseconds(300));
        }
    }

    return EXIT_SUCCESS;
}
catch (const rs2::error & e)
{
    std::cerr << "RealSense error calling "
              << e.get_failed_function() << "("
              << e.get_failed_args() << "):\n"
              << e.what() << std::endl;
    return EXIT_FAILURE;
}
catch (const std::exception& e)
{
    std::cerr << e.what() << std::endl;
    return EXIT_FAILURE;
}
