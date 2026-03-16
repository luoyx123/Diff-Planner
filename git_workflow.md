### Workflow

架构搭建好之后，你的日常开发路径就变得极其清晰安全了：

#### 场景 1：你在里面写了“2.5 D 降维”的代码，需要保存

你在 `diff-planner` 里疯狂魔改，改完之后：

Bash

```
cd ~/ws/src/diff-planner
git add .
git commit -m "feat: 注入 2.5D 梯度锁死逻辑适配小车"
git push origin main  # 代码安全地推到了你自己的 Fork 仓库里！
```

然后回到外层的工作空间，更新指针：

Bash

```
cd ~/ws
git add src/diff-planner  # 记录子模块更新到了哪个 commit
git commit -m "update: diff-planner submodule"
git push  # 推送你工作空间的主仓库
```

#### 场景 2：原作者更新了牛逼的新算法，你需要白嫖

原作者修复了 BUG 或者更新了 V 3 版本，你想拉取下来，同时保留你自己的魔改：

Bash

```
cd ~/ws/src/diff-planner

# 把原作者的最新代码拉取到本地
git fetch upstream

# 将原作者的更新合并到你当前的分支里
git merge upstream/main
```

*注：如果在合并时，原作者刚好也改了你魔改过的那几行代码，Git 会提示冲突（Conflict），你只需要手动解决一下冲突，保留你的 2.5 D 逻辑即可。*
