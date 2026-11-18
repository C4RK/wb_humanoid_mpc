# WEMT 发射器双绑带胸前支架

该支架用于替代胶带，把阶梯形 WEMT 发射器稳定固定在胸前。设计依据当前实测外形：总长
`76 mm`、宽 `39 mm`、低段高 `22 mm`、高段高 `32 mm`，其中高段长度为 `31 mm`。

## 设计假设

- 发射器底面为平面；
- `45 mm` 低段和 `31 mm` 高段沿 76 mm 长轴排列；
- 照片中带黑色开关的长侧面是侧向滑入/取出面；
- 开关凸出外壳约 `1 mm`，且位于该侧面靠近底部的位置；
- 充电时允许先把发射器从支架中取出，因此第一版不依赖未测量的充电口开孔。

如果高段长度、开关侧或端口位置与上述假设不同，应先修改参数或开孔，不要强行安装。

## 文件

- `wmet_transmitter_fit_coupon.step/.stl`：低端和高端配合间隙测试件；
- `wmet_transmitter_strap_mount.step/.stl`：完整双绑带胸前支架；
- `wmet_transmitter_strap_mount.scad`：无 CadQuery 环境下可修改的 OpenSCAD 源文件；
- `parameters.json`：全部设计参数、派生尺寸和打印建议；
- `preview_01_isometric.png`：支架等轴测图；
- `preview_02_transmitter_installed.png`：发射器和保险销装配示意；
- `preview_03_switch_side.png`：开放的开关/滑入口侧；
- `preview_04_strap_routing.png`：两条胸带的穿带方向；
- `preview_05_fit_coupon.png`：配合测试件；
- 参数化源文件：`scripts/generate_wmet_transmitter_mount.py`。
- 无 CadQuery 备用生成器：`scripts/generate_wmet_transmitter_mount_fallback.py`。

STL 可以直接送入切片软件。当前随附 STEP 是备用生成器输出的 faceted BREP，可作为三角面实体
导入支持该格式的软件，但不包含 SolidWorks 特征历史；需要平滑实体 STEP 时，应在安装
CadQuery 后运行主生成器。

## 主要尺寸

- 胸前底板：`76 × 90 × 3 mm`；
- 两组绑带槽：适配 `25 mm` 魔术绑带；
- 默认单侧宽度间隙：`0.45 mm`；
- 默认每端长度间隙：`0.40 mm`；
- 默认上方间隙：`0.60 mm`；
- 不含泡棉的最大打印高度：约 `37.6 mm`；
- 加 `3 mm` EVA 后未压缩总高度：约 `40.6 mm`；
- 保险销孔：`2.1 mm`，使用约 `87--90 mm` 长的 `1.75 mm` 打印耗材。

## 为什么从侧面滑入

发射器的低段和高段相差 10 mm，无法像普通长方体一样沿长轴通过同一高度的滑槽。本设计让
发射器从开关所在的 `+X` 侧横向滑入：低端由 22 mm 高度的限位唇固定，高端由 32 mm 高度
的限位唇固定，另一长侧为阶梯形封闭挡边。这样既能利用阶梯外形防止翻转，也能让开关侧保持
可见。

## 打印顺序

1. 先用 PLA 打印 `wmet_transmitter_fit_coupon.stl`；
2. 只把发射器从开关侧滑入测试件约 10--15 mm，确认低端和高端都能进入各自限位唇；
3. 确认不会刮伤原外壳，且上下晃动不明显后，再打印完整支架；
4. 正式件推荐 PETG，层高 `0.20 mm`、至少 4 层外壁、30--40% 填充；
5. 让平整的身体侧底面贴热床打印，通常不需要支撑；
6. 若测试件过紧或过松，应调整脚本中的 `--side-clearance`、`--end-clearance` 或
   `--height-clearance`，不要整体缩放 STL。

## 发射器安装

1. 先拔出红色示意位置的非金属保险销；
2. 让 `32 mm` 高段对准支架凸起箭头所在的 `+Y` 端；
3. 让带开关的侧面朝向支架开放的 `+X` 滑入口；
4. 保持发射器底面贴住底板，从 `+X` 侧缓慢横向滑入，直到接触封闭挡边；
5. 从一个端部导孔穿入约 `87--90 mm` 长的 `1.75 mm` 打印耗材，使其贯穿两个端部导孔；
6. 保险销位于开关侧的外侧，不穿过发射器；确认它没有压住开关；
7. 取出时先拔保险销，再沿 `+X` 方向横向滑出。

不要使用金属销、钢丝、磁铁或金属螺钉作为保险件。

## EVA 与胸带

在底板身体侧粘贴约 `3 mm` 厚的 EVA、硅胶或 TPU 防滑垫，但不要封住四个绑带槽。上下两条
`25 mm` 魔术绑带应独立绕过躯干：上带使用 `+Y` 一组槽，下带使用 `-Y` 一组槽。两条绑带
共同限制俯仰和转动，比只使用中间一条绑带稳定。

收紧程度以缓慢前举、侧举和弯肘时支架不滑动为准；不要过度收紧到影响呼吸、皮肤发白或产生
麻木。正式采集前可在皮肤或紧身衣上标出底板中心线和高段方向，以提高重复安装一致性。

## 电磁兼容注意事项

- 推荐普通 PETG 或 PLA；
- 不使用碳纤维填充、金属填充或其他导电耗材；
- 支架、胸带和保险销附近不使用磁吸扣或铁磁金属件；
- 重新佩戴、移动或旋转发射器后，必须重新完成当次电磁标定；
- 第一次正式采集前，应比较裸设备与装入支架后的静态位置/姿态噪声，确认塑料支架本身没有
  引入异常测量。

## 重新生成

安装 CadQuery 后运行：

```bash
python3 humanoid_nmpc/remote_control/scripts/generate_wmet_transmitter_mount.py
python3 humanoid_nmpc/remote_control/scripts/generate_wmet_transmitter_mount_previews.py
```

没有 CadQuery 时，可使用当前版本所采用的备用生成方式：

```bash
python3 humanoid_nmpc/remote_control/scripts/generate_wmet_transmitter_mount_fallback.py
python3 humanoid_nmpc/remote_control/scripts/generate_wmet_transmitter_mount_previews.py
```
