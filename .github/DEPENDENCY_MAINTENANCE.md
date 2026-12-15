# 依赖安全与 CI/CD 维护（#20）

根目录和 docs/_kalico 分别由 uv 管理。按 GHSA/CVE 核对修复版本；在独立分支执行 uv lock --upgrade-package <包名>，不要手工修改导出清单。保留 Python 3.9–3.14 支持；没有兼容修复版本时单独评审。

```sh
uv export --frozen -o scripts/klippy-requirements.txt --no-dev --no-hashes
uv export --frozen -o scripts/requirements_dev.txt --only-dev --no-hashes
uv lock --check
uv audit --frozen
(cd docs/_kalico && uv lock --check && uv audit --frozen)
```

执行完整测试矩阵、Ruff、文档与固件构建。合并后确认已修复告警自动关闭，不添加忽略规则代替修复。2026-12-15 页面显示 205 条开放告警，仅核查首页；锁文件升级尚待处理。

在仓库设置确认 Dependabot security updates 已启用；版本更新配置不等于启用安全更新。Dependabot 生成的锁文件 PR 若未同步导出文件，需补齐后合并。

## 发布与审计配置
GHCR 发布目标已改为 ghcr.io/wangyh775/kalico、ghcr.io/wangyh775/kalico-ci。CI 暂保留可读取的上游公开镜像引导；自有 CI 镜像发布、验证并可供 PR 读取后，在仓库 Actions variables 中设置 KALICO_CI_IMAGE=ghcr.io/wangyh775/kalico-ci:latest。月度标签、文档发布设置最小权限；新增 uv audit --frozen 根目录和文档矩阵，定期扫描及 PR 依赖变更审计。不得向不可信 PR 提供写入凭据。发布与审计仍需运行验证。
