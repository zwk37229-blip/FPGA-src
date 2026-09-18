# Git 快速上手（FPGA-src 三人协作）


> 仓库：`FPGA-src`（私有）｜只用一个分支：`main`

---

## 0. 总共只有三步

| | 做什么 | 多久 |
|---|---|---|
| **第一步** | 装 Git，填上你的名字和邮箱 | 3 分钟 |
| **第二步** | 生成一把钥匙，把「锁」交给 GitHub | 7 分钟 |
| **第三步** | 把仓库下载到电脑上 | 5 分钟 |

做完之后，你每天干活只有**七条命令**（第 5 节）。

### 先接受邀请

私有仓库必须被邀请才能访问。队长邀请你之后，你会收到一封 GitHub 邮件，
**打开邮件 → 点 `View invitation` → `Accept invitation`**。

> ⚠️ 邀请有 **7 天有效期**。过期了让队长重新发一次。

---

## 1. 装 Git，告诉它你是谁

### 1.1 安装

| 你的系统 | 怎么做 |
|---|---|
| 🪟 **Windows** | 打开 https://git-scm.com/download/win ，下载后**一路点「下一步」**，不用改任何选项 |
| 🐧 **Linux / Ubuntu** | 终端执行：`sudo apt update && sudo apt install -y git` |


**Windows 用户注意**：以后敲命令请用**开始菜单里的 `Git Bash`**，不要用 CMD。

确认装好了：

```bash
git --version        # 看到类似 git version 2.4x.x 就行
```

### 1.2 填名字和邮箱（★ 邮箱别随便填 ★）

```bash
git config --global user.name  "你的名字"
git config --global user.email "你的GitHub用户名@users.noreply.github.com"
```

邮箱这一行**照上面格式抄**：例如 GitHub 用户名是 `zhangsan`，就填
`zhangsan@users.noreply.github.com`。

> **为什么必须这样填**：如果你填真实私人邮箱，而你在 GitHub 设置里开了
> 「Block command line pushes that expose my email」，**你的 push 会被直接拒绝**，
> 报错还很难看懂。用上面这个格式永远不会踩坑。

**两个容易踩的小坑：**

**① 名字里的空格。** 引号里的内容会被**原样保存**，写错了它不会提醒你：

```bash
git config --global user.name "Zhou  WenKang"     # ❌ 中间多打了一个空格
git config --global user.name "Zhou WenKang"      # ✅ 正常一个空格
```

想知道自己现在到底存的是什么（**空格会显示成 `$` 行尾**）：

```bash
git config --get user.name | cat -A
# Zhou WenKang$      ← 正常
# Zhou  WenKang$     ← 有连续两个空格，建议重设
```

**② 邮箱有没有被 GitHub 认成你的。** 做完 2.5 之后回到
GitHub 仓库的提交记录页面（`Commits`），如果**你那次提交的头像旁边没有你的头像**、
或者提交者名字点不开你的主页，就是邮箱没对上 —— 换成
`你的用户名@users.noreply.github.com` 重设一次即可。

> 💡 **加一道保险**（可选，防止以后在没配过身份的电脑上误提交）：
>
> ```bash
> git config --global user.useConfigOnly true
> ```
>
> 设了之后，如果哪台电脑没配 `user.name`/`user.email`，Git 会**直接拒绝提交并告诉你去配**，
> 而不是拿 `zwk@zwk-Legion` 这种「主机名 + 主机名@本机」的假身份偷偷提交。

### 1.3 再配四条（照抄，两个系统一模一样）

```bash
git config --global core.quotepath false       # 中文文件名不乱码
git config --global pull.rebase true           # 让 pull 默认就是第 6 节说的模式
git config --global core.autocrlf false        # 换行符的坑，第 9 节会讲
git config --global init.defaultBranch main    # 新仓库默认叫 main
```

### 1.4 检查（★ 请逐项对照下面的输出 ★）

```bash
git config --global --list
```

**1.1 ~ 1.3 全部做完之后，你应该看到类似这样的输出：**

```
user.name=你的名字
user.email=你的用户名@users.noreply.github.com
core.quotepath=false
pull.rebase=true
core.autocrlf=false
init.defaultbranch=main
```

> 每个人电脑上还可能有别的行（`core.editor`、`color.ui`、`http.*` 等等），
> **那都是本来就有的，不用管**。你只需要确认下面 6 条**都在**。

**逐项对照表：**

| 必须出现的行 | 少了会怎样 |
|---|---|
| `user.name=...` | Git 会拿你的主机名当作者名提交，提交记录里不认识是谁 |
| `user.email=...` | 同上；邮箱形式不对还会**被 GitHub 拒绝推送** |
| `core.quotepath=false` | 中文文件名显示成 `"Git\345\277\253..."` 这种转义，看不出是哪个文件 |
| `pull.rebase=true` | `git pull` 会造出多余的合并提交，`git pull --rebase` 得每次手写（见第 6 节） |
| `core.autocrlf=false` | Windows / Linux 混用时，`git status` 会显示所有文件都被改了（见 9.2） |
| `init.defaultbranch=main` | 你自己新建仓库时默认分支叫 `master`，和团队不一致 |

**如果少了哪一条**，重新执行 1.2 / 1.3 里对应的那条命令，再跑一次 `--list` 确认。

**顺手确认一下中文文件名正常显示：**

```bash
git status
```

如果仓库里有中文名文件，正确显示是 `疑惑.md`；
如果是 `"Git\345\277\253\351\200\237\344\270\212\346\211\213.md"` 这种鬼样子，
说明 `core.quotepath=false` 没生效，重做 1.3。

> **一句话提醒**：这几条是**全局配置**，一台电脑只配一次，之后所有仓库都生效。
> 换电脑、重装系统才需要重做。

---

## 2. 生成 SSH 密钥，把公钥交给 GitHub（★ 最关键的一步 ★）

### 2.1 这一步到底在干什么

你要在自己电脑上生成**一把钥匙（私钥）和一把锁（公钥）**：

* **私钥**永远留在你电脑上，不给任何人
* **公钥**贴到 GitHub 上

以后你 `git push` 时，GitHub 用你贴上去的公钥来验证你电脑里的私钥 —— **验证是自动完成的**。

> **一句话：这就是「以后 push / pull 不用再输密码」的全部秘密。**

### 2.2 先看是不是已经有了（有就别重新生成）

```bash
🪟  ls $env:USERPROFILE\.ssh
🐧  ls -la ~/.ssh
```

| 看到什么 | 怎么做 |
|---|---|
| 有 `id_ed25519` 和 `id_ed25519.pub` | **跳到 2.4**，把公钥贴到 GitHub。贴完做 2.5 测试；测试不过再回来做 2.3 |
| 没有，或提示目录不存在 | 做 2.3 |

### 2.3 生成

```bash
ssh-keygen -t ed25519 -C "你的GitHub邮箱"
```

它会问**三个问题，全部直接按回车**（什么都不要输入）：

```
Enter file in which to save the key (/home/你/.ssh/id_ed25519):   ← 回车
Enter passphrase (empty for no passphrase):                        ← 回车
Enter same passphrase again:                                       ← 回车
```

> **第三个问题为什么要留空？** 留空 = 以后 push/pull **完全不用输任何东西**，
> 这就是我们要的效果。设了密码就得每次输，除非再配 `ssh-agent`（2.6，非必须）。

生成出来的两个文件：

| 文件 | 是什么 | 怎么处理 |
|---|---|---|
| `id_ed25519` | **私钥** | ☠️ **绝不发给任何人**（包括队长）、不上传、不贴网上 |
| `id_ed25519.pub` | **公钥** | ✅ 这个才是要贴到 GitHub 的 |

> ⚠️ **只认 `.pub` 结尾的那个。发错了等于把家门钥匙发出去了。**

### 2.4 把公钥贴到 GitHub

**第 1 步：打印公钥内容**

```bash
🪟  type $env:USERPROFILE\.ssh\id_ed25519.pub
🐧  cat ~/.ssh/id_ed25519.pub
```

输出是**一整行**，长这样：

```
ssh-ed25519 AAAAC3NzaC1lZDI1NTE5AAAAI......一长串字符...... 你的邮箱
```

**从 `ssh-ed25519` 开头一直选到结尾，整行全选复制。** 别漏字符、别多空格。

**第 2 步：贴到 GitHub**（登录**你自己的**账号）

1. 点右上角**你的头像** → **Settings**
2. 左侧栏找 **SSH and GPG keys**
   （找不到就在 Settings 顶部的搜索框搜 `SSH`）
3. 点绿色按钮 **New SSH key**
4. 填三处：

| 填什么 | 填成什么 |
|---|---|
| **Title** | 能认出这台电脑就行，例如 `我的笔记本` |
| **Key type** | 选 **Authentication Key** |
| **Key** | 粘贴刚才复制的**那一整行** |

5. 点 **Add SSH key**（可能要你再输一次 GitHub 密码确认）

> ⚠️ 三个提醒：
> 1. **公钥贴到你自己 GitHub 账号上**，不是贴到仓库里，也不用发给队长。
> 2. **各贴各的**，三个人绝不能共用一把密钥，更不能互传私钥。
> 3. 贴完就等于：**你这台电脑访问 GitHub 的任何仓库都不用再验证了**，不只这一个仓库。

### 2.5 测试：过了这步才算成功（★ 唯一标准 ★）

```bash
ssh -T git@github.com
```

**第一次**会问要不要信任 GitHub，输入 `yes` 回车（以后不再问）：

```
Are you sure you want to continue connecting (yes/no/[fingerprint])? yes
```

**看到这行 = 彻底成功：**

```
Hi 你的GitHub用户名! You've successfully authenticated, but GitHub does not provide shell access.
```

* `Hi` 后面是**你自己的用户名** → 正确
* `does not provide shell access` 是**正常提示不是错误**，它只是说 GitHub 不支持命令行登录

**看到别的：**

| 你看到 | 意思 | 怎么办 |
|---|---|---|
| `Hi 别人的用户名!` | 这台电脑上的密钥属于**另一个 GitHub 账号** | 登出 GitHub、登回你自己的账号，回 2.4 重新贴 |
| `Permission denied (publickey)` | 公钥没加成功 | 回 2.4 重做；重点检查有没有漏复制字符、有没有复制成私钥 |
| `Are you sure you want to continue connecting` | 第一次连接，正常 | 输 `yes` 回车 |
| `Host key verification failed` | 本机记录的 GitHub 指纹过期 | `ssh-keygen -R github.com`，再 `ssh -T git@github.com`，问 yes/no 就输 yes |
| `ssh: connect to host github.com port 22: Connection timed out` | 网络挡了 22 端口（**校园网常见**） | 做 2.7 |
| 🐧 `Permissions for '...' are too open` | 私钥文件权限太松 | `chmod 600 ~/.ssh/id_ed25519` 后重试 |
| 🐧 `Could not open a connection to your authentication agent` | 你设了密码但没启 ssh-agent | 做 2.6，或干脆重新生成一把留空的（2.3） |

### 2.6 只有给密钥设了密码的人需要看这里

>设置密码的时候直接按回车空就行了

**2.3 第三个问题直接回车了的话，跳过这一节。**

```
🐧 Linux / macOS：
    ssh-add ~/.ssh/id_ed25519
    （若提示 agent 没在跑：eval "$(ssh-agent -s)" 再执行上面那条）

🪟 Windows：用【管理员身份】打开 PowerShell：
    Get-Service ssh-agent | Set-Service -StartupType Automatic
    Start-Service ssh-agent
    ssh-add $env:USERPROFILE\.ssh\id_ed25519
```

> 说实话，**最简单可靠的是重新生成一把留空的密钥**（2.3 三个问题全回车），一劳永逸。

### 2.7 22 端口被墙时（校园网常见）

症状就是 2.5 里的 `port 22: Connection timed out`。用 GitHub 的备用端口绕过去：

新建/编辑这个文件（目录不存在就一起建）：

```
🪟 Windows：   C:\Users\你的用户名\.ssh\config
🐧 Linux/Mac： ~/.ssh/config
```

写入**这四行**：

```
Host github.com
  HostName ssh.github.com
  Port 443
  User git
```

保存后重新测试，还是看到 `Hi 你的用户名!` 就成功了：

```bash
ssh -T git@github.com
```

---

## 3. 把仓库下载到电脑上

### 3.1 先选好放在哪（★ 别随便选 ★）

| 要求 | 为什么 |
|---|---|
| ❌ **路径里绝对不能有中文** | Git 自己能处理，但 **FPGA 工具链（高云 Gowin / Vivado）对中文路径支持极差**，会报一些你根本查不出原因的「找不到文件」。**硬性要求。** |
| ❌ 不要有**空格** | 部分脚本不处理引号，路径带空格会直接失败 |
| ❌ **不要放 OneDrive / 坚果云 / Dropbox / iCloud** | 同步盘会同时读写 `.git` 文件夹，**可能把仓库搞坏**，出现文件回滚、随机报错这类极难排查的问题 |

推荐：

```
🪟 Windows：  D:\work\FPGA-src        （不要放 C:\Users\你\OneDrive\... 下面）
🐧 Linux/Mac： ~/work/FPGA-src
```

### 3.2 下载

```bash
# 先建目录并进去
🪟  mkdir D:\work      &&  cd /d D:\work
🐧  mkdir -p ~/work    &&  cd ~/work

# 下载（这一行两个系统完全一样）
git clone git@github.com:zwk37229-blip/FPGA-src.git

# 进去
cd FPGA-src
```

### 3.3 确认下载对了

```bash
git remote -v
```

**必须是 `git@github.com:` 开头**（不能是 `https://`）：

```
origin  git@github.com:zwk37229-blip/FPGA-src.git (fetch)
origin  git@github.com:zwk37229-blip/FPGA-src.git (push)
```

```bash
git status      # 应显示 On branch main 和 nothing to commit, working tree clean
```

**这时你文件夹里应该能看到：**

```
FPGA-src/
├── XR_FPGA.v          ← 顶层文件（★ 公共文件，别自己动）
├── communication/
├── function/
├── iic/
├── init/
├── smg_interface/
├── uart/
└── work/
```

🎉 **搞定。以后 push / pull 永远不会再问你要账号密码。**

---


## 5. 每天干活：七条命令

### 5.1 开工第一件事

```bash
cd ~/work/FPGA-src      # 或 D:\work\FPGA-src
git pull                # 把队友昨天的改动拉下来
```

### 5.2 改完代码，六步走

```bash
# ① 看自己改了哪些文件（纯查看，不会改动任何东西，随时可跑）
git status

# ② 把要提交的文件加进来（★ 写具体路径，不要用 git add . ★）
git add uart/XR_uart_ctrl.v
#   整个目录也行：  git add uart/
#   改了多个：      git add uart/ function/XR_motor.v

# ③ 提交前再看一眼
git status
git diff --staged

# ④ 提交到本地（这时还只存在你电脑上）
git commit -m "uart: 修正波特率分频系数"

# ⑤ 拉队友的改动，并把你自己的提交垫到最上面（★ 别跳过 ★）
git pull --rebase

# ⑥ 推送到 GitHub（队友才看得到）
git push

# 7.查看所有git上传的链
git log --oneline
```

>千万千万不要git add .
这样会导致别人修改好的A文件被你的旧A文件覆盖掉的
直接git add 文件名就可以了(文件夹下的要文件夹名/文件名)


### 5.3 每一步在干什么

| 步骤 | 命令 | 作用 | 出错会怎样 |
|---|---|---|---|
| ① | `git status` | 纯查看 | 不会出错 |
| ② | `git add <具体路径>` | 放进「待提交」名单 | 路径写错提示 `did not match any files` |
| ③ | `git diff --staged` | 提交前最后自查 | 不会出错 |
| ④ | `git commit -m` | 在**你自己电脑上**记一笔 | 没东西提交会提示 `nothing to commit` |
| ⑤ | `git pull --rebase` | 拉队友改动 + 垫平你的提交 | 有冲突会停下，见第 7 节 |
| ⑥ | `git push` | 上传到 GitHub | 队友刚推过会 `rejected`，回第 ⑤ 步 |

### 5.4 `git status` 的输出怎么读

| 你看到 | 意思 | 你要做什么 |
|---|---|---|
| `Changes not staged for commit:` 下面列的 | 改了但**还没 add** | `git add <文件>` |
| `Changes to be committed:` 下面列的 | 已 add，**下次 commit 会包含** | 确认后 commit |
| `Untracked files:` 下面列的 | **新文件**，Git 还没管 | 要提交就 `git add <文件>` |
| `nothing to commit, working tree clean` | 没有改动 | 没东西可提交 |

### 5.5 提交信息怎么写(可以适当写详细一点)

```
✅  uart: 修正波特率分频系数
    i2c_ctrl: 增加超时重传逻辑
    smg: 修复数码管闪烁

❌  update     改了一下     aaa     111     1111
```

格式是 `改的模块: 具体做了什么`。以后出问题全靠 `git log` 查是谁什么时候改的，
写清楚能省掉大量扯皮。

### 5.6 熟练以后的一行版（可选）

```bash
git add uart/XR_uart_ctrl.v && git commit -m "uart: 修正分频系数" && git pull --rebase && git push
```

> ⚠️ 一行版里 **`git add` 还是要写具体路径**。
> 不熟练别用一行版，一步步来才看得出是哪一步出问题。

---

## 6. 为什么 push 之前要先 `git pull --rebase`

> 不要不git pull --rebase就直接git push

这是唯一必须理解的原理，**记住一句话就够**：

> ### **`git pull --rebase` 就是 `git push` 的安全前缀。**
> **每次 push 之前无脑先执行它，不需要判断现在是什么情况。**



### 6.3 ☠️ 千万不要

```
❌  git push -f
❌  git push --force
```

它会**强行覆盖远端记录，把队友已经推上去的代码直接抹掉**，可能让队友一整天的活白干。
**这是三人协作里最严重的破坏行为。**

看到 `rejected` 的正确反应永远只有一个：`git pull --rebase` 然后 `git push`。

---

## 7. 两个人改到同一处（冲突）怎么办

### 7.1 先搞清楚什么时候会发生

| 情况 | 结果 |
|---|---|
| 改的是**不同文件** | ✅ 永远不冲突，自动合并 |
| 同一文件**不同位置** | ✅ 通常也不冲突 |
| 同一文件**同一处** | ⚠️ 会冲突，需要你手动选一次（约 3 分钟） |

**按文件分工做，这种情况基本不会出现。**

### 7.2 现象

`git pull --rebase` 会停下来，输出类似：

```
Auto-merging uart/XR_uart_ctrl.v
CONFLICT (content): Merge conflict in uart/XR_uart_ctrl.v
hint: Resolve all conflicts manually, mark them as resolved with
hint: "git add/rm <conflicted_files>", then run "git rebase --continue".
hint: To abort and get back to the state before "git rebase", run "git rebase --abort".
```

`git status` 会显示 `both modified: uart/XR_uart_ctrl.v`。

**⚠️ 第一件事：不要慌。不要关掉乱删东西，不要 `push -f`。你的代码一行都没丢。**

### 7.3 打开那个文件，会看到这个

```verilog
<<<<<<< HEAD
    parameter BAUD_DIV = 868;      // ← 这半段是【队友的版本】
=======
    parameter BAUD_DIV = 434;      // ← 这半段是【你自己的版本】
>>>>>>> 3f2a1b4 (uart: 修正波特率分频系数)
```

| 标记 | 中间的内容是 |
|---|---|
| `<<<<<<< HEAD` 到 `=======` 之间 | **队友的版本** |
| `=======` 到 `>>>>>>>` 之间 | **你自己的版本** |

> ⚠️ 在 `pull --rebase` 的冲突里，**`HEAD` 那边是队友的，下面那边才是你的**。


### 7.4 五步处理

**第 1 步：在群里问一句，** 弄清楚这两段该留哪个，别自己猜。

**第 2 步：把文件编辑成你要的样子。** 三种选择：

| 情况 | 怎么做 |
|---|---|
| 要**队友**的 | 删掉 `=======` 到 `>>>>>>>` 之间的内容 |
| 要**自己**的 | 删掉 `<<<<<<< HEAD` 到 `=======` 之间的内容 |
| **两个都要**（比如两人各加了一个模块） | 两段都保留，手工调整成能正常编译的样子 |

> ⚠️ **不管选哪种，最后必须把 `<<<<<<<`、`=======`、`>>>>>>>` 这三行全部删掉。**
> 忘了删，就等于把这三个符号推给全队，**所有人的代码都会编不过。**

**第 3 步：告诉 Git 你处理完了**

```bash
git add uart/XR_uart_ctrl.v
git rebase --continue     //在 rebase 过程中遇到冲突、你手动解决完冲突后，告诉 Git "我处理好了，继续往下 rebase"
```

**第 4 步：还有别的文件冲突就重复第 2~3 步。** 全处理完：

```bash
git status        # 应不再显示 rebase in progress
git pull --rebase
git push
```

**第 5 步：在群里说明你改了哪一行、为什么。** 下次就不会再撞。


### 9.2 `git status` 说所有文件都被改了（Windows 用户重点看）

**症状**：什么都没动，`git status` 却显示**每个文件都被修改了**。

**原因**：Windows 用 `CRLF` 换行，Linux 用 `LF`。不统一的话，Git 会认为整个文件每一行都变了。

**解决**（1.3 已配过，没配就补上）：

```bash
git config --global core.autocrlf false
```

**已经乱了**：

```bash
git status                   # 先确认只是换行符问题（内容没变）
git rm --cached -r .         # 清空索引，磁盘上的文件不动
git reset --hard             # 按统一规则重新检出
```

> ⚠️ `git reset --hard` 会**丢弃未提交的改动**。执行前先确认没有还没提交的活，或先 `git stash`。

