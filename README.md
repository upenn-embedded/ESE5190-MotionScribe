## Project Structure

To keep the repository organized and facilitate team collaboration, the project is divided into individual member directories and a shared directory.

```text
ESE5190-MotionScribe/
├── FangDong/    # FangDong's individual work
├── HaoYu/       # HaoYu's individual work
├── Public/      # Shared project resources and documentation
└── Ray/         # Ray's individual work
```

### Directory Descriptions

- **FangDong/**: Contains source code, development files, and other contributions maintained by FangDong.
- **HaoYu/**: Contains source code, development files, and other contributions maintained by HaoYu.
- **Ray/**: Contains source code, development files, and other contributions maintained by Ray.
- **Public/**: Stores shared project materials, including the project proposal, collaborative notes, common documentation, and other resources relevant to the entire team.

三个个人分支 + 三个个人目录 + 一个共享 main + **Pull Request** 合并:

![1794421227767](image/README/1794421227767.png)

```git
Create personal branch Example:

git pull --ff-only origin main
git switch -c ray
git push -u origin ray


上传自己的文件夹：
git switch ray
git status
git add -A -- Ray/
git diff --cached --name-status
git commit -m "Update Ray files"
git push origin ray


git switch fangdong
git status
git add -A -- FangDong/
git diff --cached --name-status
git commit -m "Update FangDong files"
git push origin fangdong


git switch haoyu
git status
git add -A -- HaoYu/
git diff --cached --name-status
git commit -m "Update HaoYu files"
git push origin haoyu

切换回main分支：
# 检查修改
git status
git diff --stat

# 保存两个文件的修改
git add 文件1 文件2 。。。
git commit -m "commit名称"

# 切换回 main
git switch main

# 获取最新远程更新
git pull --ff-only origin main
```
