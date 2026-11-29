/**
 ********************************************************************************************************
 *                                               示例代码
 *                                             EXAMPLE  CODE
 *
 *                      (c) Copyright 2024; SaiShu.Lcc.; Leo; https://bjsstech.com
 *                                   版权所属[SASU-北京赛曙科技有限公司]
 *
 *            The code is for internal use only, not for commercial transactions(开源学习).
 *            The code ADAPTS the corresponding hardware circuit board(智能汽车-ICAR),
 *            The specific details consult the professional(欢迎联系我们,代码持续更正，敬请关注相关开源渠道).
 *********************************************************************************************************
 * @file yfork.cpp
 * @author Leo (leo@saishukeji.com)
 * @brief Y型岔路口图像识别与规划
 * @version 0.1
 * @date 2025-05-12
 *
 * @copyright Copyright (c) 2025
 *
 */

#include "fsm/yfork.hpp"

/**
 * @brief Construct a new Fsm Yfork
 *
 * @param par
 */
FsmYfork::FsmYfork(std::shared_ptr<Params> par)
    : FSMState(FsmMode::YFORK, par)
{
}

/**
 * @brief Destroy the Fsm Yfork
 *
 */
FsmYfork::~FsmYfork()
{
}

/**
 * @brief 检查状态切换
 *
 * @return FsmMode 切换后的状态
 */
FsmMode FsmYfork::getMode()
{
    if (!params->config.yfork || !params->config.currentLapConfig->yfork || !enable)
        return FsmMode::NORMAL;

    return FsmMode::YFORK;
}

/**
 * @brief 运行FSM状态（循环主程序）
 *
 */
void FsmYfork::run(Mat &img)
{
    if (!params->config.yfork) // 该模式未启用
    {
        completed = false; // 失能时复位，确保下次使能时能重新检测
        return;
    }

    // 本圈已选择其他任务（施工区/停车场）时，Y岔路不再检测
    if (params->lapTask != 0 && params->lapTask != 3)
    {
        if (enable || step != Step::NONE)
            reset(); // 清除残留状态，避免影响其他任务的模式判断
        return;
    }

    frameNo++; // 检测窗口计数

    // park退出时通知yfork复位，防止残留forkSeen误触发
    if (params->ctrl.yforkReset)
    {
        reset();
        params->ctrl.yforkReset = false;
    }

    // 非NORMAL/YFORK模式下不干扰其他FSM（如停车区内的fork地面箭头）
    if (params->mode != FsmMode::NORMAL && params->mode != FsmMode::YFORK)
        return;

    enable = handle(img); // 处理Y型岔路口
}

/**
 * @brief 图形化显示FSM数据
 *
 * @param img
 */
void FsmYfork::show(Mat &img)
{
    if (params->mode != FsmMode::YFORK)
        return;

    putText(img, "[9] Yfork", Point(COLSIMAGE / 2 - 50, 20),
            cv::FONT_HERSHEY_TRIPLEX, 0.5, cv::Scalar(0, 255, 0), 0.5);

    // 绘制赛道边缘点
    for (int i = 0; i < params->track->pointsEdgeLeft.size(); i++)
    {
        circle(img, Point(params->track->pointsEdgeLeft[i].y, params->track->pointsEdgeLeft[i].x), 2,
               Scalar(0, 255, 0), -1); // 绿色
    }
    for (int i = 0; i < params->track->pointsEdgeRight.size(); i++)
    {
        circle(img, Point(params->track->pointsEdgeRight[i].y, params->track->pointsEdgeRight[i].x), 2,
               Scalar(0, 255, 255), -1); // 黄色
    }
    // 绘制V尖（最初选取的岔路红点）
    if (tipRow > 0 && tipCol > 0)
        circle(img, Point(tipCol, tipRow), 4, Scalar(0, 0, 255), -1);

    switch (step)
    {
    case Step::DECIDE:
        putText(img, "[9] Yfork - DECIDE", Point(100, 50), cv::FONT_HERSHEY_TRIPLEX, 0.5, cv::Scalar(0, 0, 255), 0.5);
        break;
    case Step::ENTER:
        putText(img, "[9] Yfork - ENTER " + (selectLeft ? string("LEFT") : string("RIGHT")),
                Point(100, 50), cv::FONT_HERSHEY_TRIPLEX, 0.5, cv::Scalar(0, 0, 255), 0.5);
        if (tipRow > 0 && tipCol > 0)
            circle(img, Point(tipCol, tipRow), 4, Scalar(0, 0, 255), -1);
        break;
    case Step::EXIT:
        putText(img, "[9] Yfork - EXIT " + (selectLeft ? string("LEFT") : string("RIGHT")),
                Point(100, 50), cv::FONT_HERSHEY_TRIPLEX, 0.5, cv::Scalar(0, 0, 255), 0.5);
        break;
    }
}

/**
 * @brief 重置FSM状态
 *
 */
void FsmYfork::reset(void)
{
    step = Step::NONE;
    enable = false;
    counterYfork = 0;
    timeout = 0;
    countRes = 0;
    selectLeft = false;
    forkSeen = false;
    vloss = false;
    tipRow = 0;
    tipCol = 0;
    vlossTimer = 0;
    countForkHit = 0;
    holdRow = 0;
    holdCol = 0;
    params->stationStopCompleted = false;
    params->stationStarted = false;
    params->yforkGuiding = false;
    params->yforkBranch = 0;
}

void FsmYfork::resetLap()
{
    reset();
    completed = false; // 新圈重新检测
}

/**
 * @brief 处理Y型岔路口
 *
 * @param img 所传递的图像
 * @return true
 * @return false
 */
bool FsmYfork::handle(Mat &img)
{
    if (!params->config.currentLapConfig->yfork)
        return forkSeen; // 检测到fork期间就启用YFORK模式（蜂鸣器+减速）

    switch (step)
    {
    case Step::NONE:
    {
        if (detectYfork(img))
        {
            if (!forkSeen) // 首次确认，锁定本圈任务为Y岔路
            {
                params->lapTask = 3;
                printf("[Task] lap=%d -> Y岔路\n", params->currentLap);
                fflush(stdout);
            }
            forkSeen = true;
            params->yforkGuiding = true; // 检测到fork，阻止station
        }
        else if (forkSeen)
        {
            // fork已离开画面，开始找V尖
            if (findVTip(img))
            {
                step = Step::DECIDE;
                counterYfork = 0;
                timeout = 0;
                printf("[Yfork] V尖: row=%d col=%d\n", tipRow, tipCol);
            }
        }
        return forkSeen; // 检测到fork进入YFORK模式减速，引导在V尖找到后才开始
    }

    case Step::DECIDE:
    {
        selectLeft = params->config.currentLapConfig->yforkLeft;
        params->yforkBranch = selectLeft ? 1 : 2;
        params->yforkGuiding = true; // 进入引导前阻止station
        printf("[Yfork] 方向: %s (yforkLeft=%d)\n", selectLeft ? "LEFT" : "RIGHT", (int)selectLeft);
        fflush(stdout);

        step = Step::ENTER;
        counterYfork = 0;
        timeout = 0;
        return true;
    }

    case Step::ENTER:
    {
        counterYfork++;
        timeout++;

        replanTracking(selectLeft, img);

        // 引导期间屏蔽station检测，但V尖消失后放开让station能检测停车框
        params->yforkGuiding = (holdRow > 0) && (!vloss || vlossTimer < 5);

        // 左岔路：V尖消失后左边线突变 → 已右拐驶出岔路
        //   - 当前圈启用了station时：阻止突变退出，等先停好车
        bool stationEnabled = params->config.currentLapConfig->station;
        bool stationBusy = stationEnabled && !params->stationStopCompleted;
        if (!stationBusy && selectLeft && tipRow == 0 && params->track->pointsEdgeLeft.size() > 4)
        {
            int cur = params->track->pointsEdgeLeft.back().y;
            if (countRes > 0 && abs(cur - countRes) > 25)
            {
                reset();
                completed = true;
                printf("[Yfork] 驶出岔路 (left edge)\n");
                return true;
            }
            countRes = cur;
        }

        // 右岔路：右边缘突变 → 已左拐驶出岔路
        if (!stationBusy && !selectLeft && tipRow == 0 && params->track->pointsEdgeRight.size() > 4)
        {
            int cur = params->track->pointsEdgeRight.back().y;
            if (countRes > 0 && abs(cur - countRes) > 25)
            {
                reset();
                completed = true;
                printf("[Yfork] 驶出岔路 (right edge)\n");
                return true;
            }
            countRes = cur;
        }

        // 超时退出（启用了station等多等帧等停车+突变）
        int exitTimeout = stationEnabled ? 200 : params->config.yforkExitFrames; // 引导帧数上限（可配）
        if (timeout > exitTimeout)
        {
            step = Step::EXIT;
            counterYfork = 0;
            timeout = 0;
        }
        return true;
    }

    case Step::EXIT:
    {
        step = Step::END;
        return true;
    }

    case Step::END:
    {
        reset();
        completed = true; // 完成一轮Y型岔路，防止停车区误触发
        return true;
    }
    }

    return false;
}

/**
 * @brief 检测Y型岔路口
 *
 * @param img 图像
 * @return true 检测到Y型岔路口
 * @return false 未检测到
 */
bool FsmYfork::detectYfork(Mat &img)
{
    if (completed) // 已完成一轮Y型岔路，不再检测（防止停车区fork箭头误触发）
        return false;

    // 路段窗口：只在去岔路口的那一段检测（按帧号，30fps）
    // 窗口外一律不认，避免别的路口的 choice/地面箭头被模型判成 fork 时误触发
    if (frameNo < params->config.yforkStartFrame || frameNo > params->config.yforkEndFrame)
    {
        countForkHit = 0;
        return false;
    }

    // 画面里有施工区标志 → 说明前方是施工区入口，不是 Y 型岔路
    for (int i = 0; i < params->results.size(); i++)
    {
        if (params->results[i].type == LABEL_BUSY && params->results[i].score >= 0.3f)
            return false;
    }

    // 画面里有 PARK 标志 → 说明这里是停车区/车位标识区，不是 Y 型岔路。
    // 注意：这个判断必须【无条件】生效。原来只在 params->config.park 为真时才查，
    // 而 parking 圈之外 park=false，守卫被整段跳过 → 第一圈路过停车区时，
    // 车位箭头被认成 fork 就会误触发 yfork。
    for (int i = 0; i < params->results.size(); i++)
    {
        if (params->results[i].type == LABEL_PARK && params->results[i].score >= 0.3f)
            return false;
    }

    // 抗误判：
    //   1) fork 置信度要 >= 0.30（全局阈值 0.2 太松，choice 被认成 fork 时分数通常不高）
    //   2) 同一帧里 choice 的分数不低于 fork → 判定为模型把 choice 认成 fork，不触发
    //   3) 连续 3 帧命中才算，单帧抖动无效
    float forkScore = 0.0f, choiceScore = 0.0f;
    for (int i = 0; i < params->results.size(); i++)
    {
        const PredictResult &r = params->results[i];
        if (r.type == LABEL_FORK &&
            r.height < 150 && r.width < 150 && r.height > 15 && r.width > 15 &&
            (r.y + r.height) > ROWSIMAGE * params->config.yforkMinYRatio) // 牌子要够近才算（远处小牌不算）
        {
            if (r.score > forkScore)
                forkScore = r.score;
        }
        else if (r.type == LABEL_CHOICE &&
                 r.width < 120 && r.height < 120 &&
                 (r.y + r.height / 2) > ROWSIMAGE * 0.35)
        {
            if (r.score > choiceScore)
                choiceScore = r.score;
        }
    }

    // 几何门控：只在画面里真的出现岔路分叉时才认。
    // Track::handle 逐行扫描时，某一行出现多个色块（中间有岛/缺口）才会往 spurroad 里塞点，
    // 所以 spurroad 非空 == 前方路面确实分成两股。停车区/车位箭头没有分叉，这里直接挡掉。
    bool splitSeen = !params->track->spurroad.empty();

    bool hit = splitSeen && (forkScore >= 0.30f) && (forkScore > choiceScore);

    if (hit)
        countForkHit++;
    else
        countForkHit = 0;

    // 诊断日志：每 30 帧打印一次候选框，触发时打印明细（排查 choice 被认成 fork）
    static int dbgFrame = 0;
    dbgFrame++;
    bool hitNow = (countForkHit >= 3);
    if (hitNow || (dbgFrame % 30 == 0 && forkScore > 0.0f))
    {
        printf("[Yfork-dbg] frame=%d hit=%d cnt=%d fork=%.2f choice=%.2f split=%d |", frameNo, hitNow, countForkHit, forkScore, choiceScore, (int)params->track->spurroad.size());
        for (int i = 0; i < params->results.size(); i++)
        {
            const PredictResult &r = params->results[i];
            printf(" %s%.2f(%d,%d,%dx%d)", r.label.c_str(), r.score, r.x, r.y, r.width, r.height);
        }
        printf("\n");
    }

    return hitNow;
}

/**
 * @brief 在二值图中扫描V尖（岛的底部尖端）
 *
 * @param img 二值化图像
 * @return true 找到V尖
 * @return false 未找到
 */
bool FsmYfork::findVTip(const Mat &img)
{
    // V尖已确认消失，不再接受新红点
    if (vloss)
    {
        tipRow = 0;
        tipCol = 0;
        return false;
    }

    // 只用Track的岔路红点：选最远处的（row最小 = 岛尖）
    int bestRow = 0, bestCol = 0;
    for (const auto &p : params->track->spurroad)
    {
        if (p.x > ROWSIMAGE / 4 && p.x < ROWSIMAGE - 20 &&
            (bestRow == 0 || p.x < bestRow))
        {
            bestRow = p.x;
            bestCol = p.y;
        }
    }
    if (bestRow > 0)
    {
        tipRow = bestRow;
        tipCol = bestCol;

        // 红点到达图像下方 → 标记消失
        if (tipRow > ROWSIMAGE * 0.7)
        {
            vloss = true;
            tipRow = 0;
            tipCol = 0;
        }
        return true;
    }

    // 红点从有到无 → 标记消失，后续不再接受新红点
    if (tipRow > 0)
        vloss = true;

    tipRow = 0;
    tipCol = 0;
    return false;
}

/**
 * @brief 车道线重绘：保留自然检测边缘 + V尖屏障线引导进入岔路
 *
 * @param left true=左分支, false=右分支
 */
void FsmYfork::replanTracking(bool left, const Mat &img)
{
    findVTip(img); // 更新V尖位置

    int vRow = tipRow;
    int vCol = tipCol;

    // V尖可见时保存最后位置
    if (vRow > 0 && vCol > 0)
    {
        holdRow = vRow;
        holdCol = vCol;
        vlossTimer = 0;
    }

    // V尖消失后保持引导0.6秒（18帧）
    if (vRow == 0 || vCol == 0)
    {
        if (holdRow > 0 && vlossTimer < 18)
        {
            vlossTimer++;
            vRow = holdRow;
            vCol = holdCol;
        }
        else
        {
            holdRow = 0;
            holdCol = 0;
            return;
        }
    }

    if (left)
    {
        // 左分支：右边线 = 岛左边界 + V尖垂直屏障（保留）
        vector<PointX> island;
        for (int row = vRow; row >= ROWSIMAGE / 4; row--)
        {
            int islandCol = -1;
            for (int col = vCol; col >= 0; col--)
            {
                if (img.at<uchar>(row, col) > 128)
                {
                    islandCol = col;
                    break;
                }
            }
            if (islandCol >= 0)
            {
                if (!island.empty())
                {
                    int prev = island.back().y;
                    if (abs(islandCol - prev) > 8)
                        islandCol = prev;
                }
                island.push_back(PointX(row, islandCol));
            }
        }
        reverse(island.begin(), island.end());

        vector<PointX> barrier;
        int steps = 10;
        for (int i = 1; i <= steps; i++)
        {
            float t = (float)i / steps;
            barrier.push_back(PointX(
                vRow + (ROWSIMAGE - 10 - vRow) * t,
                vCol));
        }
        params->track->pointsEdgeRight = island;
        params->track->pointsEdgeRight.insert(params->track->pointsEdgeRight.end(),
                                              barrier.begin(), barrier.end());

        // 左边缘：贝塞尔曲线左转引导线（替代图像边缘直线）
        PointX leftStart = PointX(ROWSIMAGE - 10, 60);
        PointX leftEnd = PointX(ROWSIMAGE / 3, 1);
        PointX leftMid = PointX((leftStart.x + leftEnd.x) * 0.3f, (leftStart.y + leftEnd.y) * 0.5f);
        vector<PointX> leftPoints = {leftStart, leftMid, leftEnd};
        params->track->pointsEdgeLeft = Bezier(0.02f, leftPoints);
    }
    else
    {
        // 右分支：左边缘 = 岛右边界(尖↑) + 直线屏障(尖↓→左下角) (镜像左分支)
        // 岛在二值图中为黑，从V尖往右找第一个白点=赛道边线就是岛右边界
        vector<PointX> island;
        for (int row = vRow; row >= ROWSIMAGE / 4; row--)
        {
            int rightEdge = -1;
            for (int col = vCol; col < COLSIMAGE; col++)
            {
                if (img.at<uchar>(row, col) > 128)
                {
                    rightEdge = col;
                    break;
                } // 第一个白点即停，避免跳到远处框上
            }
            if (rightEdge >= 0)
            {
                if (!island.empty())
                {
                    int prev = island.back().y;
                    if (abs(rightEdge - prev) > 8)
                        rightEdge = prev;
                }
                island.push_back(PointX(row, rightEdge));
            }
        }
        reverse(island.begin(), island.end());

        // 直线屏障：从V尖到底部左侧（镜像左分支）
        vector<PointX> barrier;
        int endCol = (int)(COLSIMAGE * 0.3f);
        int steps = 15;
        for (int i = 1; i <= steps; i++)
        {
            float t = (float)i / steps;
            barrier.push_back(PointX(
                vRow + (ROWSIMAGE - 10 - vRow) * t,
                vCol + (endCol - vCol) * t));
        }

        params->track->pointsEdgeLeft = island;
        params->track->pointsEdgeLeft.insert(params->track->pointsEdgeLeft.end(),
                                             barrier.begin(), barrier.end());
    }
    printf("[Yfork] replan dir=%s tip=(%d,%d)\n", left ? "L" : "R", tipRow, tipCol);
}

void FsmYfork::drawTip(Mat &img)
{
    if (tipRow > 0 && tipCol > 0)
        circle(img, Point(tipCol, tipRow), 4, Scalar(0, 0, 255), -1);
}
