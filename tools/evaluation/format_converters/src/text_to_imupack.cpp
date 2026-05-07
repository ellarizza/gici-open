/**
* @Function: Convert file from text (CSV) to GICI IMU pack
**/
#include "gici/stream/format_imu.h"

#include <iostream>
#include <string>
#include <cstring>
#include <cstdio>
#include <cstdlib>

int main(int argc, char** argv)
{
  if (argc < 3) {
    std::cerr << "Usage: text_to_imupack <input.csv> <output_imupack>" << std::endl;
    return -1;
  }

  FILE* fp_in = fopen(argv[1], "r");
  if (!fp_in) {
    std::cerr << "Failed to open input file: " << argv[1] << std::endl;
    return -1;
  }

  FILE* fp_out = fopen(argv[2], "wb");
  if (!fp_out) {
    std::cerr << "Failed to open output file: " << argv[2] << std::endl;
    fclose(fp_in);
    return -1;
  }

  imu_t imu;
  init_imu(&imu);

  char line[512];
  // Skip header line
  if (!fgets(line, sizeof(line), fp_in)) {
    std::cerr << "Input file is empty." << std::endl;
    free_imu(&imu);
    fclose(fp_in);
    fclose(fp_out);
    return -1;
  }

  int count = 0;
  while (fgets(line, sizeof(line), fp_in)) {
    long long ts_sec, ts_ns;
    double accel_x, accel_y, accel_z, gyro_x, gyro_y, gyro_z;

    if (sscanf(line, "%lld,%lld,%lf,%lf,%lf,%lf,%lf,%lf",
               &ts_sec, &ts_ns,
               &accel_x, &accel_y, &accel_z,
               &gyro_x, &gyro_y, &gyro_z) != 8) {
      std::cerr << "Skipping malformed line: " << line;
      continue;
    }

    imu.time.time = (time_t)ts_sec;
    imu.time.sec  = (double)ts_ns / 1e9;
    imu.acc[0]    = accel_x;
    imu.acc[1]    = accel_y;
    imu.acc[2]    = accel_z;
    imu.gyro[0]   = gyro_x;
    imu.gyro[1]   = gyro_y;
    imu.gyro[2]   = gyro_z;

    if (!gen_imu(&imu)) {
      std::cerr << "Failed to generate IMU message for ts_sec=" << ts_sec << std::endl;
      continue;
    }

    fwrite(imu.buff, sizeof(uint8_t), imu.nbyte, fp_out);
    count++;
  }

  std::cout << "Conversion complete. Total IMU records packed: " << count << std::endl;

  free_imu(&imu);
  fclose(fp_in);
  fclose(fp_out);

  return 0;
}
