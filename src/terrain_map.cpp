#include "topology_map_editor/terrain_map.hpp"

#include <algorithm>
#include <climits>
#include <cmath>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <QDir>
#include <QFileInfo>
#include <QSaveFile>
#include <yaml-cpp/yaml.h>

namespace topology_map_editor
{
namespace
{
bool near(double a, double b) {return std::abs(a - b) <= 1e-7;}

// 直接读取 PGM 标记，避免灰度解码器缩放 0/1/2 语义值。
std::string token(std::istream & in)
{
  std::string result;
  while (in >> std::ws && in.peek() == '#') {
    in.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
  }
  if (!(in >> result)) {throw std::runtime_error("PGM 文件头或像素数据不完整。");}
  return result;
}

void writeFile(const QString & path, const QByteArray & bytes)
{
  QSaveFile file(path);
  if (!file.open(QIODevice::WriteOnly) || file.write(bytes) != bytes.size() || !file.commit()) {
    throw std::runtime_error(("无法保存文件 " + path + ": " + file.errorString()).toStdString());
  }
}
}  // 匿名命名空间

double TerrainMap::yaw() const
{
  const auto & q = geometry_.origin.orientation;
  return std::atan2(2 * q.w * q.z, 1 - 2 * q.z * q.z);
}

bool TerrainMap::updateGeometry(const nav_msgs::msg::OccupancyGrid & map)
{
  const auto & g = map.info;
  const auto & p = g.origin.position;
  const auto & q = g.origin.orientation;
  if (!g.width || !g.height || g.width > INT_MAX || g.height > INT_MAX ||
    !std::isfinite(g.resolution) || g.resolution <= 0 || map.header.frame_id.empty() ||
    !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
    !std::isfinite(q.x) || !std::isfinite(q.y) || !std::isfinite(q.z) ||
    !std::isfinite(q.w) || !near(q.x, 0) || !near(q.y, 0) ||
    std::abs(q.z * q.z + q.w * q.w - 1) > 1e-5)
  {
    throw std::runtime_error("/map 地图信息无效：需要有效的平面地图和单位四元数。");
  }
  // 忽略占据值和时间戳，只比较全部空间元数据。
  const bool changed = !ready_ || frame_id_ != map.header.frame_id ||
    geometry_.width != g.width || geometry_.height != g.height ||
    geometry_.resolution != g.resolution || geometry_.origin != g.origin;
  if (changed) {
    std::vector<uint8_t> empty(static_cast<size_t>(g.width) * g.height, NONE);
    terrain_grid_.swap(empty);
    resetHistory();
    geometry_ = g;
    frame_id_ = map.header.frame_id;
    ready_ = true;
  }
  return changed;
}

bool TerrainMap::worldToCell(double x, double y, int & mx, int & my) const
{
  if (!ready_ || !std::isfinite(x) || !std::isfinite(y)) {return false;}
  const double dx = x - geometry_.origin.position.x;
  const double dy = y - geometry_.origin.position.y;
  const double c = std::cos(yaw()), s = std::sin(yaw());
  const double gx = std::floor((c * dx + s * dy) / geometry_.resolution);
  const double gy = std::floor((-s * dx + c * dy) / geometry_.resolution);
  if (gx < 0 || gy < 0 || gx >= geometry_.width || gy >= geometry_.height) {return false;}
  mx = static_cast<int>(gx);
  my = static_cast<int>(gy);
  return true;
}

bool TerrainMap::paint(int mx, int my, int size, uint8_t value)
{
  if (!ready_ || value > TUNNEL || size < 1 || size > 30 ||
    mx < 0 || my < 0 || mx >= static_cast<int>(geometry_.width) ||
    my >= static_cast<int>(geometry_.height)) {return false;}
  bool changed = false;
  // 笔刷大小表示栅格边长，也支持偶数尺寸。
  for (int y = std::max(0, my - size / 2);
    y < std::min(static_cast<int>(geometry_.height), my - size / 2 + size); ++y)
  {
    for (int x = std::max(0, mx - size / 2);
      x < std::min(static_cast<int>(geometry_.width), mx - size / 2 + size); ++x)
    {
      auto & cell = terrain_grid_[static_cast<size_t>(y) * geometry_.width + x];
      if (cell != value && pending_edit_.empty()) {pending_edit_ = terrain_grid_;}
      changed |= cell != value;
      cell = value;
    }
  }
  return changed;
}

bool TerrainMap::paintLine(
  int start_x, int start_y, int end_x, int end_y, int size, uint8_t value)
{
  bool changed = false;
  int x = start_x;
  int y = start_y;
  const int dx = std::abs(end_x - start_x);
  const int sx = start_x < end_x ? 1 : -1;
  const int dy = -std::abs(end_y - start_y);
  const int sy = start_y < end_y ? 1 : -1;
  int error = dx + dy;

  // 直线栅格算法会访问线段经过的每个栅格，包括两个端点。
  while (true) {
    changed |= paint(x, y, size, value);
    if (x == end_x && y == end_y) {break;}
    const int double_error = 2 * error;
    if (double_error >= dy) {
      error += dy;
      x += sx;
    }
    if (double_error <= dx) {
      error += dx;
      y += sy;
    }
  }
  return changed;
}

void TerrainMap::finishEdit()
{
  if (pending_edit_.empty()) {return;}
  if (pending_edit_ != terrain_grid_) {
    // 全图快照只保留最近 20 次编辑。
    if (undo_history_.size() == 20) {undo_history_.erase(undo_history_.begin());}
    undo_history_.push_back(std::move(pending_edit_));
  }
  pending_edit_.clear();
}

bool TerrainMap::undo()
{
  finishEdit();
  if (undo_history_.empty()) {return false;}
  terrain_grid_ = std::move(undo_history_.back());
  undo_history_.pop_back();
  return true;
}

void TerrainMap::clear()
{
  finishEdit();
  if (std::any_of(terrain_grid_.begin(), terrain_grid_.end(), [](uint8_t v) {return v != NONE;})) {
    pending_edit_ = terrain_grid_;
    std::fill(terrain_grid_.begin(), terrain_grid_.end(), NONE);
    finishEdit();
  }
}

void TerrainMap::resetHistory()
{
  pending_edit_.clear();
  undo_history_.clear();
}

void TerrainMap::save(const std::string & yaml_path) const
{
  if (!ready_) {throw std::runtime_error("请先等待收到 /map 地图。");}
  const QFileInfo info(QString::fromStdString(yaml_path));
  const QString image_name = info.completeBaseName() + ".pgm";
  QByteArray pgm = "P5\n" + QByteArray::number(geometry_.width) + " " +
    QByteArray::number(geometry_.height) + "\n255\n";
  for (uint32_t row = 0; row < geometry_.height; ++row) {
    const size_t offset = static_cast<size_t>(geometry_.height - 1 - row) * geometry_.width;
    pgm.append(reinterpret_cast<const char *>(terrain_grid_.data() + offset), geometry_.width);
  }
  YAML::Emitter out;
  out.SetDoublePrecision(17);
  out << YAML::BeginMap << YAML::Key << "image" << YAML::Value << image_name.toStdString()
      << YAML::Key << "frame_id" << YAML::Value << frame_id_
      << YAML::Key << "resolution" << YAML::Value << static_cast<double>(geometry_.resolution)
      << YAML::Key << "origin" << YAML::Value << YAML::Flow << YAML::BeginSeq
      << geometry_.origin.position.x << geometry_.origin.position.y << yaw() << YAML::EndSeq
      << YAML::Key << "width" << YAML::Value << geometry_.width
      << YAML::Key << "height" << YAML::Value << geometry_.height;
  // 标准二维地图的 z=0；非零高度的平面地图作为可选扩展保留。
  if (geometry_.origin.position.z != 0) {
    out << YAML::Key << "origin_z" << YAML::Value << geometry_.origin.position.z;
  }
  out << YAML::Key << "encoding" << YAML::Value << YAML::BeginMap
      << YAML::Key << "none" << YAML::Value << 0
      << YAML::Key << "slope" << YAML::Value << 1
      << YAML::Key << "tunnel" << YAML::Value << 2 << YAML::EndMap << YAML::EndMap;
  if (!out.good()) {throw std::runtime_error("地形 YAML 编码失败。");}
  writeFile(info.absoluteDir().filePath(image_name), pgm);
  writeFile(info.absoluteFilePath(), QByteArray(out.c_str()) + "\n");
}

void TerrainMap::load(const std::string & yaml_path)
{
  if (!ready_) {throw std::runtime_error("请先等待收到 /map 地图。");}
  const auto doc = YAML::LoadFile(yaml_path);
  const auto origin = doc["origin"];
  const double angle = origin[2].as<double>();
  const double z = doc["origin_z"] ? doc["origin_z"].as<double>() : 0.0;
  if (doc["width"].as<uint32_t>() != geometry_.width ||
    doc["height"].as<uint32_t>() != geometry_.height ||
    !near(doc["resolution"].as<double>(), geometry_.resolution) ||
    !near(origin[0].as<double>(), geometry_.origin.position.x) ||
    !near(origin[1].as<double>(), geometry_.origin.position.y) ||
    !near(z, geometry_.origin.position.z) ||
    !near(std::sin(angle - yaw()), 0) || !near(std::cos(angle - yaw()), 1) ||
    doc["frame_id"].as<std::string>() != frame_id_)
  {
    throw std::runtime_error("地形地图的尺寸、分辨率或坐标信息与当前地图不一致。");
  }
  const auto encoding = doc["encoding"];
  if (encoding["none"].as<int>() != 0 || encoding["slope"].as<int>() != 1 ||
    encoding["tunnel"].as<int>() != 2)
  {
    throw std::runtime_error("地形编码必须为 none=0、slope=1、tunnel=2。");
  }
  const QFileInfo info(QString::fromStdString(yaml_path));
  const QString image = QString::fromStdString(doc["image"].as<std::string>());
  std::ifstream in(info.absoluteDir().absoluteFilePath(image).toStdString(), std::ios::binary);
  if (!in) {throw std::runtime_error("无法打开地形 PGM 文件。");}
  const auto magic = token(in);
  const auto w = token(in), h = token(in), maximum = token(in);
  if ((magic != "P5" && magic != "P2") || w != std::to_string(geometry_.width) ||
    h != std::to_string(geometry_.height) ||
    (maximum != "255" && maximum != "2"))
  {
    throw std::runtime_error("PGM 格式或尺寸不正确，需要 8 位 P5/P2 图像。");
  }
  if (magic == "P5") {
    const int separator = in.get();
    if (separator == '\r' && in.peek() == '\n') {in.get();}
    else if (separator != ' ' && separator != '\n' && separator != '\t' && separator != '\r') {
      throw std::runtime_error("PGM 像素数据分隔符无效。");
    }
  }
  std::vector<uint8_t> loaded(terrain_grid_.size());
  for (uint32_t row = 0; row < geometry_.height; ++row) {
    for (uint32_t x = 0; x < geometry_.width; ++x) {
      int value;
      if (magic == "P5") {value = in.get();}
      else {
        const auto sample = token(in);
        if (sample != "0" && sample != "1" && sample != "2") {
          throw std::runtime_error("地形 PGM 含有无效语义值，只允许 0、1、2。");
        }
        value = sample[0] - '0';
      }
      if (value < 0 || value > 2) {throw std::runtime_error("地形 PGM 像素不完整或包含非法值，只允许 0、1、2。");}
      loaded[static_cast<size_t>(geometry_.height - 1 - row) * geometry_.width + x] =
        static_cast<uint8_t>(value);
    }
  }
  // 所有元数据字段和像素都校验通过后才提交加载结果。
  terrain_grid_.swap(loaded);
  resetHistory();
}
}  // namespace topology_map_editor
