# 协作与仓库资产管理

## 文件如何管理

- Git 跟踪源码、launch/config、Docker 配置、测试、文档及用于复核的现有小型实验结果。
- Python 缓存、catkin 构建目录、日志、本机环境文件、rosbag 和生成压缩包由 `.gitignore` 排除。
- `explore_ws_ros1.tar.gz` 是分发产物，应从明确的提交重新打包，按需上传 GitHub Release；开发时使用源码仓库。
- 大型视频、逐帧地图、原始数据放外部存储或另行规划 Git LFS；在文档中记录下载位置、生成命令、配置和对应提交。
- 已有仿真结果不代表真机验证。新增结果请保留策略、参数、场景、随机种子及原始 CSV，避免覆盖历史对比依据。
- 不提交账号令牌、密码、SSH 私钥或实际 `.env`；需要配置示例时使用无密钥的 `.env.example`。

## 第一次加入

由仓库所有者在 GitHub 仓库 Settings → Collaborators 中邀请协作者。协作者接受后：

```bash
git clone https://github.com/WhiteElephant08/auto_explore.git
cd auto_explore
git switch -c feat/your-task
```

每个人使用自己的 GitHub 账号和本机 Git 提交身份。私有仓库的克隆与推送需要该账号获得访问权限。

## 每项任务的流程

先在 Issue 中写清目标与验收方式，约定谁修改哪些模块。一个任务使用一个分支，例如 `feat/coverage-export`、`fix/return-home`、`docs/robot-setup`。

```bash
# 工作区干净时，从最新主分支开始
git switch main
git pull --ff-only
git switch -c feat/coverage-export

# 修改后先检查差异，逐个添加本次任务的文件
git status
git diff
git add path/to/changed_file
git diff --cached
git commit -m "feat: explain the actual change"
git push -u origin feat/coverage-export
```

推送分支后在 GitHub 创建 Pull Request，说明修改目的、运行方法与实际验证结果，请另一人审阅后合入 main。不要把未执行的检查写成通过。main 保持可运行；功能未完成时留在分支或 Draft PR。

## 同步与冲突

在自己的功能分支提交好当前工作，再同步主分支：

```bash
git fetch origin
git merge origin/main
```

有冲突时用 `git status` 查看文件，和相关作者确认要保留的逻辑，编辑解决后逐个 `git add`，再 `git commit`。要放弃本次合并可使用 `git merge --abort`。不要对共享分支使用强制推送，也不要在不理解影响时执行 `git reset --hard` 或 `git clean -fd`。

已合入主分支的错误通常通过 `git revert <commit>` 创建撤销提交，保留协作历史。发布前验证相应提交，再创建版本 tag；将打包文件附到该版本的 Release，记录对应提交与验证环境。

## 项目检查

ROS 安装、构建、仿真和真机步骤见 README.md 与交接文档.md。纯算法检查可以在装有 numpy、scipy、pytest 的环境中运行：

```bash
PYTHONPATH=src/auto_explore/src python -m pytest src/auto_explore/test
```

ROS/catkin 构建和真机导航需要对应环境单独验证。
