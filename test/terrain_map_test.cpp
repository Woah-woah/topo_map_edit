#include "topology_map_editor/terrain_map.hpp"
#include <cmath>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <QFile>
#include <QTemporaryDir>
#include <yaml-cpp/yaml.h>

using topology_map_editor::TerrainMap;

void check(bool result, const char * message)
{
  if (!result) {throw std::runtime_error(message);}
}

template<typename Function>
void rejects(Function function)
{
  bool rejected = false;
  try {function();} catch (const std::exception &) {rejected = true;}
  check(rejected, "Expected invalid input to be rejected");
}

int main()
{
  try {
    QTemporaryDir dir;
    check(dir.isValid(), "Temporary directory failed");
    const std::string path = dir.filePath("terrain.yaml").toStdString();
    TerrainMap terrain;
    rejects([&]() {terrain.save(path);});
    nav_msgs::msg::OccupancyGrid map;
    map.header.frame_id = "map";
    map.info.width = 3;
    map.info.height = 2;
    map.info.resolution = 0.5;
    map.info.origin.position.x = -2;
    map.info.origin.position.y = 4;
    map.info.origin.orientation.w = 1;
    check(terrain.updateGeometry(map), "First map must initialize");
    terrain.paint(0, 0, 1, 1);
    terrain.paint(1, 0, 1, 2);
    terrain.finishEdit();
    terrain.paint(2, 1, 1, 1);
    terrain.finishEdit();
    check(terrain.undo() && terrain.terrain_grid_[5] == 0 &&
      terrain.terrain_grid_[0] == 1 && terrain.terrain_grid_[1] == 2, "Undo last stroke only");
    check(terrain.undo() && terrain.terrain_grid_ == std::vector<uint8_t>(6, 0),
      "Whole stroke undo");
    check(!terrain.undo(), "Empty history");
    check(terrain.paintLine(0, 0, 2, 1, 1, TerrainMap::SLOPE), "Diagonal line");
    terrain.finishEdit();
    check(terrain.terrain_grid_ == std::vector<uint8_t>({1, 0, 0, 0, 1, 1}),
      "Bresenham line cells");
    check(terrain.undo() && terrain.terrain_grid_ == std::vector<uint8_t>(6, 0),
      "Undo complete line");
    check(terrain.paintLine(0, 0, 2, 1, 2, TerrainMap::TUNNEL), "Wide line");
    terrain.finishEdit();
    check(terrain.terrain_grid_ == std::vector<uint8_t>(6, TerrainMap::TUNNEL),
      "Wide line brush");
    check(terrain.undo(), "Undo wide line");
    terrain.paint(0, 0, 1, 0);
    terrain.finishEdit();
    check(!terrain.undo(), "No-op stroke added history");
    terrain.paint(0, 0, 1, 1);
    check(terrain.undo() && terrain.terrain_grid_[0] == 0, "Undo during stroke");
    terrain.paint(0, 0, 1, 1);
    terrain.finishEdit();
    terrain.clear();
    check(terrain.undo() && terrain.terrain_grid_[0] == 1, "Undo clear");
    check(terrain.undo() && terrain.terrain_grid_[0] == 0, "Undo before clear");
    int x, y;
    check(terrain.worldToCell(-1.75, 4.25, x, y) && x == 0 && y == 0, "First cell");
    check(terrain.worldToCell(-0.75, 4.75, x, y) && x == 2 && y == 1, "Last cell");
    check(!terrain.worldToCell(-2.01, 4, x, y), "Negative edge");
    check(!terrain.worldToCell(-0.5, 4, x, y), "Upper X edge");
    check(!terrain.worldToCell(-2, 5, x, y), "Upper Y edge");
    check(!terrain.paint(-1, 0, 3, 1), "Outside brush center");
    check(terrain.paint(0, 0, 1, 1), "Slope paint");
    check(terrain.paint(2, 1, 1, 2), "Tunnel paint");
    const auto expected = terrain.terrain_grid_;
    map.data.assign(6, 100);
    map.header.stamp.sec = 100;
    check(!terrain.updateGeometry(map) && terrain.terrain_grid_ == expected, "Repeated map erased terrain");
    terrain.save(path);
    QFile pgm(dir.filePath("terrain.pgm"));
    check(pgm.open(QIODevice::ReadOnly), "PGM open");
    const auto bytes = pgm.readAll();
    const QByteArray header("P5\n3 2\n255\n");
    check(bytes.left(header.size()) == header, "PGM header");
    check(bytes.mid(header.size()) == QByteArray("\0\0\2\1\0\0", 6), "Raw pixels or Y flip wrong");
    terrain.terrain_grid_.assign(6, 0);
    terrain.load(path);
    check(terrain.terrain_grid_ == expected, "Round trip changed semantics");
    check(!terrain.undo(), "Loading must reset undo history");

    auto metadata = YAML::LoadFile(path);
    const auto writeMetadata = [&]() {std::ofstream out(path); out << metadata;};
    for (const auto * field : {"width", "height", "resolution", "frame_id"}) {
      metadata = YAML::LoadFile(path);
      const auto original = YAML::Clone(metadata[field]);
      if (std::string(field) == "frame_id") {metadata[field] = "other";}
      else {metadata[field] = 99;}
      writeMetadata();
      rejects([&]() {terrain.load(path);});
      check(terrain.terrain_grid_ == expected, "Failed load changed terrain");
      metadata[field] = original;
      writeMetadata();
    }
    for (int i = 0; i < 3; ++i) {
      metadata["origin"][i] = metadata["origin"][i].as<double>() + 0.1;
      writeMetadata();
      rejects([&]() {terrain.load(path);});
      metadata["origin"][i] = metadata["origin"][i].as<double>() - 0.1;
      writeMetadata();
    }
    // 无效像素和截断栅格都必须保留当前已编辑地图。
    pgm.close();
    check(pgm.open(QIODevice::WriteOnly), "PGM rewrite");
    pgm.write(header + QByteArray("\0\0\3\1\0\0", 6));
    pgm.close();
    rejects([&]() {terrain.load(path);});
    check(terrain.terrain_grid_ == expected, "Invalid pixel changed terrain");
    check(pgm.open(QIODevice::WriteOnly), "PGM truncate");
    pgm.write(header + QByteArray("\0", 1));
    pgm.close();
    rejects([&]() {terrain.load(path);});
    check(terrain.terrain_grid_ == expected, "Truncated PGM changed terrain");
    check(pgm.open(QIODevice::WriteOnly), "P2 write");
    pgm.write("P2\n# 语义 ID\n3 2\n2\n0 0 2\n1 0 0\n");
    pgm.close();
    terrain.load(path);
    check(terrain.terrain_grid_ == expected, "P2 scaled semantic IDs");

    map.info.origin.orientation.z = std::sin(0.5 * 1.5707963267948966);
    map.info.origin.orientation.w = std::cos(0.5 * 1.5707963267948966);
    check(terrain.updateGeometry(map), "Yaw change not detected");
    check(terrain.terrain_grid_ == std::vector<uint8_t>(6, 0), "Geometry change did not reset");
    check(terrain.worldToCell(-2.75, 5.25, x, y) && x == 2 && y == 1, "Rotated map cell");
    terrain.paint(0, 0, 3, 2);
    check(terrain.terrain_grid_ == std::vector<uint8_t>({2, 2, 0, 2, 2, 0}), "Brush edge clipping");
    terrain.paint(0, 0, 1, 0);
    check(terrain.terrain_grid_[0] == 0, "Erase");
    terrain.save(path);
    terrain.load(path);
    map.header.frame_id = "other";
    check(terrain.updateGeometry(map), "Frame change must reset");
    map.info.resolution = 0;
    rejects([&]() {terrain.updateGeometry(map);});
    std::cout << "Terrain geometry, brush, raw PGM/Y flip, validation and round trip passed.\n";
    return 0;
  } catch (const std::exception & e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
