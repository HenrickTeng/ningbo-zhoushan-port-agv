# 梅东码头公开地图来源

港方内部施工图、总平面 CAD 没有公开下载渠道。

本目录保存的是 OpenStreetMap 公开数据，许可为 ODbL：

- `meidong_terminal.osm`：way 544521507，宁波舟山港股份有限公司梅东集装箱码头分公司
- `meishan_osm.json`：同一区域的码头轮廓、内部 service 道路和周边道路

生成教学大场景：

```bash
python3 maps/generate_meishan.py
```
