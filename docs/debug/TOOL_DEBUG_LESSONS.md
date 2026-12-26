# 工具排障记录

## TOOL-001　同一时刻的两次运行需要不同目录

**[BUG] 已关闭**　Windows 主机离线测试，未使用板卡。首次连续调用 create_run 时两次时间读数相同，第二次建目录触发 FileExistsError，原目录未被覆盖。以下日志来自固定时间复现，首次临时终端输出没有单独保存。

**定位**　使用固定 UTC 时间和同一 P1-B 模拟任务重复执行两次。[修复前记录](../../../outputs/edgevision-pocket/planning/TOOL-001/before-test.log)中第二次 mkdir 触发 WinError 183，退出码 1。时间戳格式包含微秒，系统时钟仍可能连续返回相同值。

**修复**　[归档脚本](../../scripts/pocket_workflow.py)保留 UTC 前缀，利用 tempfile.mkdtemp 原子创建独立目录。若仅允许复用同名目录，会有覆盖上一轮记录的风险。

**回归**　运行 python -B tests/test_pocket_workflow.py -v。固定同一时间，验证两个目录不相同、首轮笔记未被替换、两份清单的编号各自正确。另验异常分类与行号。[修复后记录](../../../outputs/edgevision-pocket/planning/TOOL-001/after-test.log)两项通过，退出码 0。

**[NOTE]** 归档工具的回归不计入 P1-B 设备验收。日志含本机路径，公开前须另做脱敏副本。
