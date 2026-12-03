#include "QMEC/Jobs/JobSystem.h"

#include <stdexcept>
#include <utility>

namespace qmec::core
{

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
            for (std::size_t i = 0; i < workerCount; i++)
            {
                workers_.emplace_back(&JobSystem::WorkerLoop, this);
            }
        }
        catch (...)
        {

            Shutdown();
            throw;
        }
    }



    JobSystem::~JobSystem()
    {
        Shutdown();
    }



    void JobSystem::Submit(std::function<void()> job)
    {
        if (!job)
            throw std::invalid_argument("Cannot submit an empty job.");

        {
            std::lock_guard<std::mutex> lock(queueMutex_);

            if (stopping_)
                throw std::runtime_error("Cannot submit jobs to a stopped JobSystem.");

            jobQueue_.push(std::move(job));

            ++outstandingJobs_;
        }

        condition_.notify_one();
    }



    void JobSystem::WaitIdle()
    {
        std::unique_lock<std::mutex> lock(idleMutex_);

        idleCondition_.wait(lock, [this]()
            {
                return outstandingJobs_.load() == 0;
            });
    }

    void JobSystem::Shutdown()
    {
        {
            std::lock_guard<std::mutex> lock(queueMutex_);

            if (stopping_)
                return;

            stopping_ = true;
        }


        condition_.notify_all();
        for (std::thread& worker : workers_)
        {
            if (worker.joinable())
                worker.join();
        }
    }


    std::size_t JobSystem::GetWorkerCount() const noexcept
    {
        return workers_.size();
    }
    void JobSystem::WorkerLoop()
    {
        while (true)
        {
            Job job;

            {
                std::unique_lock<std::mutex> lock(queueMutex_);
                condition_.wait(lock, [this]() {return stopping_ || !jobQueue_.empty(); });

                if (stopping_ && jobQueue_.empty())
                    return;
                job = std::move(jobQueue_.front());
                jobQueue_.pop();
            }

            try
            {
                job();
            }
            catch (...)
            {

            }

            if (--outstandingJobs_ == 0)
            {

                {
                    std::lock_guard<std::mutex> lock(idleMutex_);
                }

                idleCondition_.notify_all();
            }
        }
    }
}
