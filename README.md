# 镖架调试指南

## 目标运行环境
- 电脑：MOREFINE M9 Pro
- 系统：Ubuntu 24

## Docker Compose配置
使用docker运行，docker-compose.yml作为配置。
当前配置包含两个运行容器：

`dart_running_env`：飞镖的运行容器

`dart_debug_env`：飞镖的调试容器

两个容器用同一份镜像构建，运行容器挂载install目录，调试容器直接挂载当前目录代码并直接在上面调参，调好并改好代码。在二者ROS_DOMAIN_ID不同：正式运行容器`67`，调试容器`69`。

### 如何使用
初次配置或者更改了`docker-compose.yml`配置或者需要更新镜像文件的情况下输入以下命令
```bash
docker compose up -d --remove-orphans #最后这个参数用于防止遗留孤儿容器
```
这个命令用于创建容器，自动移除旧配置的容器

初次使用会同时启动两个容器，不影响正常使用。

重启后会自动启动`dart_running_env`容器，`dart_debug_env`容器不会自动启动

使用`docker compose exec dart_running_env bash`进入运行容器

调试时需要关闭运行容器，并打开调试容器

```bash
docker compose stop
docker compose start dart_debug_env
```
使用`docker compose exec dart_debug_env bash`进入调试容器

不要运行`docker compose down`，这会销毁已有的容器，已有的配置会没了，比较麻烦

如果镜像要更新，在`docker-compose.yml`更改`images:`的内容并按照第一步重新构建。

如果是小测试或者改一些配置参数，可以在先调试容器里面直接测试：
使用`docker compose up -d dart_debug_env`重建，容器造坏了也用这个命令重建。

### 调试
按照上面的方式正常启动之后，使用foxglove输入小电脑IP`ws://192.168.1.81:8765`就可以连接了

调试完成，如果改好了参数或者代码

