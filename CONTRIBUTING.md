# 协作说明

本仓库是 MC02 重装机器人电控工程。`main` 只保留经过实车验证、可烧录的版本，所有人通过分支 + Pull Request 合入。

## 分支约定

- `main`：稳定版本，开启分支保护，禁止直接推送，必须 PR + 1 人 approve。
- 功能分支命名：
  - `feature/xxx` 新功能（如 `feature/anti-jam`）
  - `fix/xxx` 修 bug（如 `fix/pitch-lower-limit`）
  - `tune/xxx` 调参（如 `tune/gimbal-pid`）

```bash
git switch -c fix/pitch-lower-limit   # 从最新 main 开分支
# 修改、Keil 编译
git add <文件>
git commit -m "Pitch 下限缓冲扩展到 1°"
git push -u origin fix/pitch-lower-limit
```

推送后在 GitHub 创建 Pull Request，等至少一人 review 通过后合并。

## 代码约定

- 框架、命名和函数风格沿用 DJI `standard_robot` 和本仓库现有结构。
- 控制参数集中放在对应头文件，不散落在 .c 里：
  - 底盘/云台总体参数：`application/robot_config.h`
  - 发射：`application/shoot.h`
  - 云台：`application/gimbal_task.h`
- 按模块分工（云台、发射、底盘各管各的文件），改别人模块的常量前先在 Issue 里说一声。
- 不提交构建产物和调试日志：`MDK-ARM/` 编译输出、`*.hex`、`logs/` 已在 `.gitignore` 中忽略，不要强制添加。
- 提交信息用中文，一句话说清改了什么、为什么。

## 参数与实车验证

- 只有实车验证过的参数才能合入 `main`；试验性参数留在功能分支并注明"未验证"。
- 每次实车调参后，把实测结果（串口日志、波形）附在对应 Issue 或 PR 里，方便追溯。
- 涉及云台、发射、越阶的改动，交车前确认车体固定、活动范围无人。

## Issue

- 发现的问题、待做的验证都用 Issue 记录（如"Pitch 下限回弹待复测"）。
- PR 描述里关联 Issue，例如 `Closes #3`，合并后自动关闭。

## 版本发布

- 每次实车验证完成，在 `main` 上打 tag 并发布 GitHub Release，说明本版变化：

```bash
git tag -a v2.1 -m "简要说明"
git push origin v2.1
gh release create v2.1 --title "V2.1" --notes "本版改动"
```
