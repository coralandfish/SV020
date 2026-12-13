# 扫描重建入门｜先试拍 3 张，再扫一整圈

**目标**　用物体表面的亮纹照片生成三维点云。先确认程序能从真实照片提取条纹、算出交点，再花时间拍完整圈。三张图只能检查处理流程，无法证明整圈能拼好或尺寸准确。

## 1　选择参数

| 你的情况 | 用哪个文件 |
|---|---|
| 原设备位置、镜头焦距和对焦均未变，图像仍为未裁切的 1280 × 720 | 先用仓库自带的 [presets/params_candidate.json](../presets/params_candidate.json) 试扫 |
| 刚按[标定教程](calibration.md)生成了新参数 | 将新文件复制到 `data/params_candidate.json` |
| 换了设备、重新安装或无法确认相对位置 | 先按[标定教程](calibration.md)重算，再用新参数 |

**旧参数的限制**　它来自历史棋盘观测复算。23 张光平面照片中使用了 21 张，严格求交通过点数为 0。13 张转轴照片仅覆盖约 122°。程序以宽松模式处理这些候选参数，可能出现变形或重影，不能据此报告实测尺寸精度。配套的 [angles_scan.json](../presets/angles_scan.json) 是 36 帧等步长模板，实际角度需要自己记录。

## 2　打开程序所在目录

在[仓库首页](https://github.com/coralandfish/SV020)点 **Code → Download ZIP**，完整解压。已经下载整仓的人直接打开能看到 `reconstruction` 和 `presets` 的那层目录。只下载旧版单独源码压缩包时，里面没有这两个配套 JSON 文件。

在文件资源管理器地址栏输入 `powershell` 并回车。以下命令逐行运行。需要 Python 3.12，第一次安装依赖需要联网。

```powershell
python --version
python -m pip install -r .\reconstruction\requirements.txt
New-Item -ItemType Directory -Force .\trial, .\scan
```

根据第 1 步，**只执行下面两行中的一行**。后面命令会使用这个窗口记住的 `$params`。如果关闭过窗口，回来后重新选一次。

```powershell
$params = ".\presets\params_candidate.json"   # 使用仓库里的旧参数
$params = ".\data\params_candidate.json"      # 使用本次新标定参数
```

## 3　先拍 3 张，检查能否得到点云

1. 取下棋盘。选一个哑光、不透明、轮廓有变化的物体，放在转台中心，固定好，防止转动时滑动。
2. 相机、激光器保持标定时的位置。检查相机画面，物体要完整入镜，表面亮纹清楚，避免大面积过曝。保持原始分辨率、焦距和对焦。
3. 将起点记为 0°，沿标定时的正方向依次转到 10°、20°。每次停稳再拍，分别保存到 `trial`，命名为 `scan_000.png`、`scan_010.png`、`scan_020.png`。原图是 JPG 就保留 JPG 后缀。
4. 确认 `trial` 里只有这三张图。以下第一行会写入试拍角度表，仅适用于上述三个实际角度。角度不同请修改数组。

```powershell
Set-Content -Path .\trial\angles_scan.json -Value '[0,10,20]' -Encoding ascii
python .\reconstruction\main.py --params $params --scan .\trial --no-mask
```

打开终端提示的 `reconstruction/results/run_…/` 文件夹。看 `trace.png` 里的绿色标记是否沿着物体亮纹，再看 `frames.csv` 的最终点数。**三帧都能提取到合理截线时再继续。** 若点数全为 0 或绿色标记落在背景上，先看本页末尾的排查表。

## 4　拍完整圈并核对角度

若物体没有移动，可把试拍的 3 张**图片**复制到 `scan`，从 30° 继续。不要复制试拍角度表。若中途挪过物体，从 0° 重新拍一组。

| 第几张 | 转台角度 | 文件名示例 |
|---|---|---|
| 1 | 0° | `scan_000.png` |
| 2 | 10° | `scan_010.png` |
| 3 | 20° | `scan_020.png` |
| 4～35 | 30°～340° | `scan_030.png` 至 `scan_340.png` |
| 36 | 350° | `scan_350.png` |

只在 **0° 起步、正向每次 10°、36 张齐全** 时复制模板。360° 和起点重复，不必再拍。复制命令会覆盖 `scan` 内的同名表，已有实测表时直接使用实测表。

```powershell
Copy-Item .\presets\angles_scan.json .\scan\angles_scan.json
```

**缺帧时怎么办？** 例如漏拍了 20°，就用记事本打开 `scan/angles_scan.json`，仅删掉 `20,`，保留 30° 和后面所有实际角度。程序按文件名排序，第一张对应数组第一个数字，以此类推。文件名用三位补零。不要混入截图、检查图或同一张照片的另一种格式。若转向相反，按时间顺序编号并记录实际带符号角度，如 `[0,-10,-20]`。文件里只写数字、英文逗号和方括号，不加度数符号。

运行前可用以下命令核对张数和排列。每张图都应有一个角度，数量相等还要核对顺序。

```powershell
$photos = @(Get-ChildItem .\scan -File | Where-Object { $_.Extension -match '^\.(png|jpe?g|bmp|tiff?)$' } | Sort-Object Name)
$angles = Get-Content .\scan\angles_scan.json -Raw | ConvertFrom-Json
"照片 $($photos.Count) 张，角度 $($angles.Count) 个"
for ($i = 0; $i -lt $photos.Count; $i++) { "$($photos[$i].Name)  $($angles[$i])" }
```

## 5　生成并查看三维模型

```powershell
python .\reconstruction\main.py --params $params --scan .\scan
```

候选参数不要加 `--standard`。等待终端给出有效帧数和原始点数。每次运行会新建结果目录，按这一次打印的路径找文件。

| 输出文件 | 用途 |
|---|---|
| `experimental_raw.ply` | 原始点云。用 CloudCompare 或 MeshLab 打开，拖动旋转，先看轮廓是否连贯。 |
| `experimental_filtered.ply` | 滤波成功时生成。和原始点云对比，检查细节是否丢失。 |
| `experimental_surface.obj` | 截线连续时可生成开放曲面。没有 OBJ 时仍可查看和提交 PLY。 |
| `trace.png`、`frames.csv`、`record.json` | 查看条纹、逐帧点数及参数记录。保存整个结果目录，便于复查。 |

## 常见问题

| 现象 | 先这样处理 |
|---|---|
| 找不到文件或找不到 Python | 确认窗口打开在仓库根目录。运行 `Test-Path $params` 应返回 True。找不到 Python 时先参照[标定教程第 1 步](calibration.md)。 |
| 提示缺少角度或角度多余 | 核对照片数量、顺序和缺帧。检查是否误存为 `angles_scan.json.txt`。 |
| 条纹被滤掉或完整扫描点数很少 | 在完整扫描命令末尾加 `--no-mask` 重试，比较两次的 `frames.csv`。 |
| 有亮纹但没有有效交点 | 检查参数来源、分辨率和设备位置。旧参数有低夹角问题，持续失败时重新标定。 |
| 重影、双层或扭曲 | 核对旋转方向、照片与角度是否错位、物体是否滑动。仍有明显重影时复核转轴标定。 |

想了解计算过程，可查看[重建算法原理](../reconstruction/使用说明与算法原理.md)。

