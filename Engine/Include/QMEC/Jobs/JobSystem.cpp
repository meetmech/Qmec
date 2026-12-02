
#include "JobSystem.h"

#include <stdexcept>
#include <utility>

namespace qmec::core
{
    // ------------------------------------------------------------
    // Constructor
    // ------------------------------------------------------------

    JobSystem::JobSystem(std::size_t workerCount)
    {
        if (workerCount == 0)
        {
            workerCount = std::thread::hardware_concurrency();

            if (workerCount == 0)
                workerCount = 1;
        }

        workers_.reserve(workerCount);

        try
        {
            for (std::size_t i = 0; i < workerCount; ++i)
            {
                workers_.emplace_back(&JobSystem::WorkerLoop, this);
            }
        }
        catch (...)
        {
            // If thread creation fails partway through,
            // stop and join the threads already created.
            Shutdown();
            throw;
        }
    }

    // ------------------------------------------------------------
    // Destructor
    // ------------------------------------------------------------

    JobSystem::~JobSystem()
    {
        Shutdown();
    }

    // ------------------------------------------------------------
    // Submit
    // ------------------------------------------------------------

    void JobSystem::Submit(std::function<void()> job)
    {
        if (!job)
            throw std::invalid_argument("Cannot submit an empty job.");

        {
            std::lock_guard<std::mutex> lock(queueMutex_);

            if (stopping_)
                throw std::runtime_error("Cannot submit jobs to a stopped JobSystem.");

            jobQueue_.push(std::move(job));

            // Count the job before workers can retrieve it.
            ++outstandingJobs_;
        }

        // Wake one worker because one new job is available.
        condition_.notify_one();
    }

    // ------------------------------------------------------------
    // Worker Loop
    // ------------------------------------------------------------

    void JobSystem::WorkerLoop()
    {
        while (true)
        {
            Job job;

            {
                std::unique_lock<std::mutex> lock(queueMutex_);

                // Sleep until work arrives or shutdown is requested.
                condition_.wait(lock, [this]()
                    {
                        return stopping_ || !jobQueue_.empty();
                    });

                // Shutdown requested and no remaining work.
                if (stopping_ && jobQueue_.empty())
                    return;

                // Retrieve one job from the queue.
                job = std::move(jobQueue_.front());
                jobQueue_.pop();
            }

            // Execute outside the queue lock.
            try
            {
                job();
            }
            catch (...)
            {
                // Prevent an exception from terminating this worker.
                // A proper job error-reporting mechanism can be added later.
            }

            // Mark this job as completed.
            if (--outstandingJobs_ == 0)
            {
                // Synchronize with WaitIdle() before notifying it.
                {
                    std::lock_guard<std::mutex> lock(idleMutex_);
                }

                idleCondition_.notify_all();
            }
        }
    }

    // ------------------------------------------------------------
    // Wait Idle
    // ------------------------------------------------------------

    void JobSystem::WaitIdle()
    {
        std::unique_lock<std::mutex> lock(idleMutex_);

        idleCondition_.wait(lock, [this]()
            {
                return outstandingJobs_.load() == 0;
            });
    }

    // ------------------------------------------------------------
    // Shutdown
    // ------------------------------------------------------------

    void JobSystem::Shutdown()
    {
        {
            std::lock_guard<std::mutex> lock(queueMutex_);

            if (stopping_)
                return;

            stopping_ = true;
        }

        // Wake every worker so they can finish and exit.
        condition_.notify_all();

        // Wait for all worker threads to finish.
        for (std::thread& worker : workers_)
        {
            if (worker.joinable())
                worker.join();
        }
    }

    // ------------------------------------------------------------
    // Get Worker Count
    // ------------------------------------------------------------

    std::size_t JobSystem::GetWorkerCount() const noexcept
    {
        return workers_.size();
    }
}
