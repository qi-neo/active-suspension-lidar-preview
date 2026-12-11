# 隐私与脱敏策略

本文件定义 `qi-neo` 账号 5 个公开仓库的脱敏边界。此前「论文 PDF 已脱敏」只是一句口头承诺，
项目仓与展示仓的边界没有统一定义；这里把它写成可执行、可在 CI 里校验的规则。

## 一、两条边界

| 仓库类型 | 仓库 | 允许出现 | 禁止出现 |
|---|---|---|---|
| **展示仓**（求职门面） | `qi-neo`（profile README）、`qi-neo.github.io`（主页） | 真实姓名、公开联系邮箱、学校/届别、获奖 | 学号、真实 Wi-Fi SSID、任何口令/密钥 |
| **项目仓**（代码、论文、硬件、固件、日志） | `active-suspension-lidar-preview`、`unilidar-driver`、`maixcam-esp32-tcp-stepper-motor` | 占位符、脱敏后的实验数据 | 学号、个人邮箱、真实 SSID、真实密码/token、密钥、`secrets.h` |

一句话：**展示仓保留姓名 + 邮箱用于联系；项目仓不出现任何可定位到个人或真实网络/凭据的字面量。**

## 二、仓库里只用占位符

| 类别 | 公开示例 | 处理方式 |
|---|---|---|
| 学号 | `<YOUR_STUDENT_ID>` | 真实学号不得进入项目仓库 |
| 真实 SSID | `<YOUR_WIFI_SSID>` | 固件从本地 `secrets.h` 读取 |
| 个人邮箱 | `<YOUR_PERSONAL_EMAIL>` | 展示仓可保留公开求职邮箱 |
| Wi-Fi 密码 / token | `<YOUR_WIFI_PASSWORD>` / `<YOUR_AUTH_TOKEN>` | 从本地凭据文件或环境变量读取 |

策略、检查脚本和测试也适用，不为它们豁免。测试只使用虚构数据。

## 三、校验与防护

- CI 扫描 Git 已跟踪及未忽略的 UTF-8 文件，用字段结构识别内嵌配置，
  并拒绝未被忽略或已跟踪的 `secrets.h`、`.env`。输出只包含文件、行号和类别。
- 结构规则不能识别散落在任意文字中的个人值，也不扫描二进制、子模块内部、
  忽略的本地文件或历史提交。对已知值，用仓库外的 UTF-8 名单补做精确扫描；
  一行一个值，不把名单传给 CI，也不把值写进命令行。
- 可另行启用 GitHub Secret Scanning 等凭据扫描。清理当前文件不等于清理历史。

## 四、运行检查

```bash
python3 tools/check_privacy.py
python3 tools/check_privacy.py --denylist /path/outside/repo/private-denylist.txt
python3 -m unittest discover -s tests -p test_privacy_scan.py
```

MaixCAM 仓库使用 `tools/check_no_secrets.py`，同样支持 `--denylist`。

## 五、历史处置记录

- 论文 PDF 早期已脱敏；文字版 `docs/paper/*.md` 保留 OCR 原貌，不含个人信息。
- `esp32_tcp_stepper.ino` 的 `WIFI_SSID` / 密码 / token 已外置到 `secrets.h`（P0-6）。
- maixcam `README.md` 里 CSDN 迁移示例残留的真实 SSID 已在 P2 改为占位符。
