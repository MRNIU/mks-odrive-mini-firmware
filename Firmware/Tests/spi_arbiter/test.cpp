#ifdef NDEBUG
#undef NDEBUG
#endif
#include <functional>
#include <vector>
#include "spi.h"

// Compile the production queue/IRQ implementation against the fake HAL.
#define __STM32_GPIO_HPP
#define __STM32_SYSTEM_H
#include "../../Drivers/STM32/stm32_spi_arbiter.cpp"

static std::function<HAL_StatusTypeDef()> start_dma;
static std::function<HAL_StatusTypeDef(uint32_t)> start_sync;
static std::function<void()> on_delay;
static std::function<void(DMA_HandleTypeDef*)> irq;
static unsigned reinitialized, setup_ms, waited_ms;
static uint32_t now_ms;

HAL_StatusTypeDef HAL_SPI_DeInit(SPI_HandleTypeDef*) { assert(!critical_depth); return HAL_OK; }
HAL_StatusTypeDef HAL_SPI_Init(SPI_HandleTypeDef*) {
    assert(!critical_depth);
    ++reinitialized;
    now_ms += setup_ms;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_SPI_Transmit_DMA(SPI_HandleTypeDef*, uint8_t*, uint16_t) { return start_dma(); }
HAL_StatusTypeDef HAL_SPI_Receive_DMA(SPI_HandleTypeDef*, uint8_t*, uint16_t) { return start_dma(); }
HAL_StatusTypeDef HAL_SPI_TransmitReceive_DMA(SPI_HandleTypeDef*, uint8_t*, uint8_t*, uint16_t) { return start_dma(); }
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef* spi, uint8_t* tx, uint8_t* rx, uint16_t n, uint32_t timeout) {
    assert(!critical_depth && spi->enabled && n == 1);
    spi->pTxBuffPtr = tx;
    spi->pRxBuffPtr = rx;
    return start_sync(timeout);
}
HAL_StatusTypeDef HAL_SPI_Transmit(SPI_HandleTypeDef* spi, uint8_t* tx, uint16_t n, uint32_t timeout) {
    return HAL_SPI_TransmitReceive(spi, tx, nullptr, n, timeout);
}
HAL_StatusTypeDef HAL_SPI_Receive(SPI_HandleTypeDef* spi, uint8_t* rx, uint16_t n, uint32_t timeout) {
    return HAL_SPI_TransmitReceive(spi, nullptr, rx, n, timeout);
}
uint32_t HAL_GetTick() { return now_ms; }
void HAL_DMA_IRQHandler(DMA_HandleTypeDef* stream) { assert(!critical_depth); irq(stream); }
HAL_StatusTypeDef HAL_DMA_Abort_IT(DMA_HandleTypeDef* stream) {
    assert(stream->State == HAL_DMA_STATE_BUSY);
    stream->State = HAL_DMA_STATE_ABORT;
    return HAL_OK;
}
void osDelay(unsigned ms) {
    waited_ms += ms;
    assert(!critical_depth && ms == 1 && waited_ms <= 2000);
    now_ms += ms;
    if (on_delay) on_delay();
}

struct Fixture {
    DMA_HandleTypeDef tx{}, rx{};
    SPI_TypeDef registers{};
    SPI_HandleTypeDef spi{{}, &registers, &tx, &rx};
    Stm32SpiArbiter arbiter{&spi};
    struct Transfer {
        Stm32SpiArbiter::SpiTask task{};
        std::function<void(bool)> done;
        uint8_t buf[2]{};
        bool cs_high = true;
        Transfer() {
            task.tx_buf = task.rx_buf = buf;
            task.length = 1;
            task.ncs_gpio.state = &cs_high;
            task.on_complete_ctx = this;
            task.on_complete = [](void* ctx, bool success) {
                auto& t = *static_cast<Transfer*>(ctx);
                assert(!critical_depth && t.cs_high);
                Stm32SpiArbiter::release_task(&t.task);
                t.done(success);
            };
        }
    };
    unsigned starts = 0;
    Fixture() {
        reinitialized = setup_ms = waited_ms = 0;
        now_ms = 0;
        on_delay = nullptr;
        start_dma = [this] {
            assert(!critical_depth);
            ++starts;
            return HAL_OK;
        };
        start_sync = nullptr; // Unexpected polling is a test failure.
    }
    void enqueue(Transfer& t) {
        assert(Stm32SpiArbiter::acquire_task(&t.task));
        arbiter.transfer_async(&t.task);
    }
};

static void rejected_head_and_reused_task() {
    Fixture f;
    Fixture::Transfer a, b;
    std::vector<bool> results;
    a.done = [&](bool ok) {
        results.push_back(ok);
        if (results.size() == 1) f.enqueue(a);
    };
    b.done = [&](bool ok) { results.push_back(ok); };
    start_dma = [&] {
        assert(!critical_depth);
        if (++f.starts == 1) {
            f.enqueue(b);  // A higher priority request arrives during HAL start.
            return HAL_BUSY;
        }
        return HAL_OK;
    };
    f.enqueue(a);
    assert(f.starts == 2 && b.cs_high == false && a.cs_high);
    f.arbiter.on_complete(true);
    assert(f.starts == 3 && !a.cs_high);
    f.arbiter.on_complete(true);
    assert((results == std::vector<bool>{false, true, true}));
    f.arbiter.on_complete(false);  // Spurious callback on idle bus.
    assert(f.starts == 3 && results.size() == 3);
}

static void blocking_transfer_honors_timeout_without_retaining_task() {
    Fixture f;
    Fixture::Transfer busy, next;
    bool busy_done = false;
    busy.done = [&](bool ok) { assert(ok); busy_done = true; };
    f.enqueue(busy);
    {
        Fixture::Transfer pending;
        assert(!f.arbiter.transfer(pending.task.config, pending.task.ncs_gpio,
                                   pending.buf, nullptr, 1, 1000));
        assert(waited_ms == 1000 && f.starts == 1 && !busy_done);
        assert(!busy.cs_high && busy.task.next == nullptr && pending.cs_high);
    }
    f.arbiter.on_complete(true); // Late completion after the caller left scope.
    assert(busy_done && busy.cs_high && f.starts == 1);

    unsigned sync_calls = 0;
    start_sync = [&](uint32_t timeout) {
        assert(timeout == 10 && !next.cs_high);
        assert(f.spi.pTxBuffPtr == next.buf && !f.spi.pRxBuffPtr);
        ++sync_calls;
        return HAL_OK;
    };
    assert(f.arbiter.transfer(next.task.config, next.task.ncs_gpio,
                              next.buf, nullptr, 1, 10));
    assert(sync_calls == 1 && next.cs_high && !f.spi.pTxBuffPtr);
}

static void blocking_and_queued_transfers_share_the_bus() {
    Fixture f;
    Fixture::Transfer busy, t, queued;
    now_ms = UINT32_MAX - 1;
    busy.done = [](bool ok) { assert(ok); };
    f.enqueue(busy);
    on_delay = [&] { if (waited_ms == 3) f.arbiter.on_complete(true); };
    t.task.config.CLKPolarity = 1;
    queued.task.config = t.task.config; // Retry setup even without a mode change.
    setup_ms = 2;
    bool done = false;
    queued.done = [&](bool ok) { assert(ok); done = true; };
    start_sync = [&](uint32_t timeout) {
        assert(timeout == 5 && now_ms == 3 && !t.cs_high && busy.cs_high);
        assert(f.spi.pTxBuffPtr == t.buf && f.spi.pRxBuffPtr == t.buf);
        f.enqueue(queued);
        f.arbiter.on_complete(true); // No active DMA to complete during polling.
        assert(f.starts == 1 && queued.cs_high && !done);
        now_ms += timeout;
        f.spi.overrun = true;
        return HAL_TIMEOUT;
    };
    assert(!f.arbiter.transfer(t.task.config, t.task.ncs_gpio, t.buf, t.buf, 1, 10));
    assert(t.cs_high && !f.spi.pTxBuffPtr && !f.spi.pRxBuffPtr && !f.spi.overrun);
    assert(reinitialized == 2 && f.spi.enabled && f.starts == 2 && !queued.cs_high);
    f.arbiter.on_complete(true);
    assert(done && queued.cs_high);
}

static void polling_timeout_leaves_no_interrupt_owner() {
    Fixture f;
    {
        Fixture::Transfer t;
        start_sync = [&](uint32_t timeout) {
            assert(timeout == 1000 && !t.cs_high && !f.starts);
            now_ms += timeout;
            return HAL_TIMEOUT;
        };
        assert(!f.arbiter.transfer({}, t.task.ncs_gpio, t.buf, nullptr, 1, 1000));
        assert(now_ms == 1000 && t.cs_high && !f.spi.pTxBuffPtr && !f.spi.pRxBuffPtr);
    }
    f.arbiter.on_complete(false);
    Fixture::Transfer next;
    start_sync = [&](uint32_t timeout) {
        assert(timeout == 4 && reinitialized == 1 && !next.cs_high);
        return HAL_OK;
    };
    assert(f.arbiter.transfer({}, next.task.ncs_gpio, next.buf, next.buf, 1, 4));
    assert(next.cs_high && f.starts == 0);
}

static void blocking_transfer_checks_budget_and_arguments() {
    Fixture f;
    Fixture::Transfer t;
    assert(!f.arbiter.transfer({}, t.task.ncs_gpio, t.buf, nullptr, 1, 0));
    assert(!f.arbiter.transfer({}, t.task.ncs_gpio, nullptr, nullptr, 1, 10));
    assert(!f.arbiter.transfer({}, t.task.ncs_gpio, t.buf, nullptr, 0, 10));
    assert(!f.arbiter.transfer({}, t.task.ncs_gpio, t.buf, nullptr, 65536, 10));
    assert(!waited_ms && !f.starts && t.cs_high);
    t.task.config.CLKPolarity = 1;
    setup_ms = 5;
    assert(!f.arbiter.transfer(t.task.config, t.task.ncs_gpio, t.buf, nullptr, 1, 5));
    assert(now_ms == 5 && t.cs_high);
    start_sync = [&](uint32_t timeout) {
        assert(timeout == HAL_MAX_DELAY && !f.spi.pTxBuffPtr && f.spi.pRxBuffPtr == t.buf);
        return HAL_OK;
    };
    assert(f.arbiter.transfer(t.task.config, t.task.ncs_gpio, nullptr, t.buf, 1, HAL_MAX_DELAY));
    assert(!f.spi.pRxBuffPtr && t.cs_high);
}

static void rejected_successor_is_removed() {
    Fixture f;
    Fixture::Transfer a, b, c;
    std::vector<bool> results;
    a.done = b.done = c.done = [&](bool ok) { results.push_back(ok); };
    start_dma = [&] { return ++f.starts == 2 ? HAL_ERROR : HAL_OK; };
    f.enqueue(a); f.enqueue(b); f.enqueue(c);
    f.arbiter.on_complete(true);
    assert(f.starts == 3 && !c.cs_high);
    f.arbiter.on_complete(true);
    assert((results == std::vector<bool>{true, false, true}));
}

static void dma_error_waits_for_both_streams_and_reinitializes() {
    Fixture f;
    Fixture::Transfer a, b;
    std::vector<bool> results;
    a.done = b.done = [&](bool ok) { results.push_back(ok); };
    f.enqueue(a); f.enqueue(b);
    f.tx.State = f.rx.State = HAL_DMA_STATE_BUSY;
    // Full-duplex TX on this HAL does not call HAL_SPI_ErrorCallback.
    irq = [&](DMA_HandleTypeDef* stream) {
        stream->State = HAL_DMA_STATE_READY;
        stream->ErrorCode = HAL_DMA_ERROR_TE;
    };
    f.arbiter.handle_dma_irq(&f.tx);
    assert(results.empty() && f.starts == 1 && f.rx.State == HAL_DMA_STATE_ABORT);
    irq = [](DMA_HandleTypeDef* stream) { stream->State = HAL_DMA_STATE_READY; };
    f.arbiter.handle_dma_irq(&f.rx);
    assert((results == std::vector<bool>{false}) && reinitialized == 1 && !b.cs_high);
    f.arbiter.on_complete(true);
    assert((results == std::vector<bool>{false, true}));
}

static void combined_and_nested_dma_callbacks_complete_only_one_task() {
    Fixture f;
    Fixture::Transfer a, b;
    std::vector<bool> results;
    a.done = b.done = [&](bool ok) { results.push_back(ok); };
    f.enqueue(a); f.enqueue(b);
    f.tx.State = f.rx.State = HAL_DMA_STATE_BUSY;
    irq = [&](DMA_HandleTypeDef* stream) {
        stream->State = HAL_DMA_STATE_READY;
        if (stream == &f.rx) {
            f.arbiter.on_complete(true);
            f.arbiter.handle_dma_irq(&f.tx);
            assert(results.empty() && f.starts == 1);
            f.arbiter.on_complete(false);
        }
    };
    f.arbiter.handle_dma_irq(&f.rx);
    assert((results == std::vector<bool>{false}) && f.starts == 2);
    f.arbiter.on_complete(true);
    assert((results == std::vector<bool>{false, true}));
}

int main() {
    blocking_transfer_honors_timeout_without_retaining_task();
    blocking_and_queued_transfers_share_the_bus();
    polling_timeout_leaves_no_interrupt_owner();
    blocking_transfer_checks_budget_and_arguments();
    rejected_head_and_reused_task();
    rejected_successor_is_removed();
    dma_error_waits_for_both_streams_and_reinitializes();
    combined_and_nested_dma_callbacks_complete_only_one_task();
}
