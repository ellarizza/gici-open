#include "gici/stream/format_image.h"
#include <opencv2/opencv.hpp>
#include <iostream>
#include <string>
#include <vector>

const int image_width = 2560;
const int image_height = 720;
const int image_step = 1;

int main(int argc, char ** argv)
{
  char imagepack_path[1024];
  if (argc < 2) {
    return -1;
  } else if (argc == 2) {
    strcpy(imagepack_path, argv[1]);
  }

  if (image_step != 1) {
    std::cerr << "We only support image input with step size of 1!" << std::endl;
    return -1;
  }

  FILE *fp_imagepack = fopen(imagepack_path, "rb");  // Changed to "rb" for binary
  if (!fp_imagepack) {
    std::cerr << "Failed to open input file: " << imagepack_path << std::endl;
    return -1;
  }
  std::cout << "Opened input file: " << imagepack_path << std::endl;  // CHECK 1

  const int EXACT_MESSAGE_SIZE = 1843231;
  char buf[EXACT_MESSAGE_SIZE];
  sprintf(buf, "%s.timestamp.txt", imagepack_path);
  FILE *fp_image_timestamp = fopen(buf, "w");

  std::string folder;
  int pos_to_cut = 0;
  for (int i = 0; i < strlen(imagepack_path); i++) {
    if (imagepack_path[i] == '/') pos_to_cut = i;
    folder.push_back(imagepack_path[i]);
  }
  folder = folder.substr(0, pos_to_cut);
  std::string cmd = "mkdir -p " + folder + "/images/";  // Added -p flag
  system(cmd.data());

  fprintf(fp_image_timestamp, "# timestamp filename\r\n");

  int n = 0;
  int image_count = 0;  // CHECK 2: Counter for images
  int bytes_processed = 0;  // CHECK 3: Total bytes read
  
  img_t img;
  init_img(&img, image_width, image_height, image_step);
  
  std::cout << "Starting to read file..." << std::endl;  // CHECK 4
  
  while ((n = fread(buf, sizeof(char), EXACT_MESSAGE_SIZE, fp_imagepack)) != 0)
  {
    bytes_processed += n;
    //d::cout << "Read " << n << " bytes (total: " << bytes_processed << ")" << std::endl;  // CHECK 5
    
    for (int i = 0; i < n; i++) {
      int result = input_image(&img, buf[i]);  // CHECK 6: Store result
      
      if (!result) continue;
      
      // CHECK 7: Image successfully decoded
      image_count++;
      std::cout << "\n=== Image #" << image_count << " successfully decoded ===" << std::endl;
      std::cout << "  Timestamp: " << img.time.time << "." << img.time.sec << std::endl;
      std::cout << "  Dimensions: " << img.width << "x" << img.height << std::endl;
      std::cout << "  Step: " << img.step << std::endl;
      
      char timestamp_str[32], filename_buf[64], filepath_buf[128];
      sprintf(timestamp_str, "%17.6lf", (double)img.time.time + img.time.sec);
      sprintf(filename_buf, "images/%s.png", timestamp_str);
      sprintf(filepath_buf, "%s/%s", folder.data(), filename_buf);
      
      std::cout << "  Writing to: " << filepath_buf << std::endl;  // CHECK 8
      
      fprintf(fp_image_timestamp, "%s %s\r\n", timestamp_str, filename_buf);
      
      cv::Mat image_mat(img.height, img.width, CV_8UC(img.step), img.image);
      
      // CHECK 9: Verify image data
      if (image_mat.empty()) {
        std::cerr << "  ERROR: OpenCV Mat is empty!" << std::endl;
      } else {
        std::cout << "  Mat size: " << image_mat.cols << "x" << image_mat.rows << std::endl;
      }
      
      bool write_success = cv::imwrite(filepath_buf, image_mat);
      
      // CHECK 10: Verify write success
      if (write_success) {
        std::cout << "  ✓ Image written successfully" << std::endl;
      } else {
        std::cerr << "  ✗ ERROR: Failed to write image!" << std::endl;
      }
    }
  }

  // CHECK 11: Final summary
  std::cout << "\n=== Conversion Complete ===" << std::endl;
  std::cout << "Total bytes processed: " << bytes_processed << std::endl;
  std::cout << "Total images decoded: " << image_count << std::endl;

  fclose(fp_image_timestamp);
  fclose(fp_imagepack);
  free_img(&img);
  return 0;
}